#include "arctos_hardware_interface/arctos_system_interface.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "arctos_hardware_interface/mks_can_protocol.hpp"
#include "arctos_hardware_interface/mks_client.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "transport_configuration.hpp"

namespace arctos_hardware_interface {

namespace {
// Look up an optional string parameter in a URDF parameter map
std::string get_param_or(const std::unordered_map<std::string, std::string>& params,
                         const std::string& key, const std::string& default_value) {
    const auto it = params.find(key);
    return (it != params.end() && !it->second.empty()) ? it->second : default_value;
}

// Parse a boolean URDF parameter ("true" or "1" evaluates to true)
bool parse_bool(const std::string& value) {
    return value == "true" || value == "True" || value == "TRUE" || value == "1";
}
int bounded_integer(const std::string& text, int min, int max) {
    std::size_t parsed = 0;
    const int value = std::stoi(text, &parsed);
    if (parsed != text.size() || value < min || value > max) {
        throw std::invalid_argument("Invalid parameter value: " + text);
    }
    return value;
}
}  // namespace

ArctosInterface::ArctosInterface() = default;
ArctosInterface::~ArctosInterface() = default;

hardware_interface::CallbackReturn ArctosInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Commit the configuration only after hardware and joint parameters have validated.
    transport_config_.reset();
    std::unique_ptr<TransportConfiguration> configuration;
    try {
        configuration = std::make_unique<TransportConfiguration>(
            parse_transport_configuration(info_.hardware_parameters));
        can_timeout_ms_ =
            bounded_integer(get_param_or(info_.hardware_parameters, "can_timeout_ms", "20"), 1,
                            std::numeric_limits<int>::max());
        default_speed_rpm_ = static_cast<uint16_t>(bounded_integer(
            get_param_or(info_.hardware_parameters, "default_speed_rpm", "300"), 0, 65535));
        acceleration_ = static_cast<uint8_t>(
            bounded_integer(get_param_or(info_.hardware_parameters, "acceleration", "10"), 0, 255));
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Invalid hardware parameter: %s", e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Parse per-joint CAN ID, gear ratio, and inversion flags
    joints_.clear();
    joints_.reserve(info_.joints.size());
    for (size_t i = 0; i < info_.joints.size(); ++i) {
        const auto& joint_info = info_.joints[i];
        JointMotorConfig cfg{};
        cfg.joint_name = joint_info.name;
        try {
            // Default motor_id to 1-based joint index when omitted from URDF
            cfg.motor_id = static_cast<uint16_t>(bounded_integer(
                get_param_or(joint_info.parameters, "motor_id", std::to_string(i + 1)), 1, 2047));
            cfg.gear_ratio = std::stod(get_param_or(joint_info.parameters, "gear_ratio", "1.0"));
            cfg.inverted = parse_bool(get_param_or(joint_info.parameters, "inverted", "false"));
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "Invalid parameter for joint '%s': %s",
                         joint_info.name.c_str(), e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (!std::isfinite(cfg.gear_ratio) || cfg.gear_ratio <= 0.0) {
            RCLCPP_ERROR(get_logger(), "Joint '%s' must have positive gear_ratio (got %.3f)",
                         cfg.joint_name.c_str(), cfg.gear_ratio);
            return hardware_interface::CallbackReturn::ERROR;
        }
        joints_.push_back(cfg);
    }

    transport_config_ = std::move(configuration);
    RCLCPP_INFO(get_logger(), "Initialized ArctosInterface with %zu joints", joints_.size());
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArctosInterface::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) try {
    can_.reset();
    if (!transport_config_) {
        throw std::logic_error("CAN transport parameters were not initialized");
    }
    can_ = open_transport(*transport_config_);

    // Initialize state and command interfaces to zero until motors are read on activation
    for (const auto& joint : joints_) {
        const std::string pos_if = joint.joint_name + "/" + hardware_interface::HW_IF_POSITION;
        const std::string vel_if = joint.joint_name + "/" + hardware_interface::HW_IF_VELOCITY;
        if (has_state(pos_if)) {
            set_state(pos_if, 0.0);
        }
        if (has_state(vel_if)) {
            set_state(vel_if, 0.0);
        }
        if (has_command(pos_if)) {
            set_command(pos_if, 0.0);
        }
        if (has_command(vel_if)) {
            set_command(vel_if, 0.0);
        }
    }

    RCLCPP_INFO(get_logger(), "Opened configured CAN transport");
    return hardware_interface::CallbackReturn::SUCCESS;
} catch (const std::exception& error) {
    can_.reset();
    RCLCPP_ERROR(get_logger(), "CAN configuration failed: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn ArctosInterface::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    can_.reset();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArctosInterface::on_error(
    const rclcpp_lifecycle::State& previous_state) {
    return on_cleanup(previous_state);
}

hardware_interface::CallbackReturn ArctosInterface::on_shutdown(
    const rclcpp_lifecycle::State& previous_state) {
    return on_cleanup(previous_state);
}

hardware_interface::CallbackReturn ArctosInterface::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) try {
    if (!can_) {
        RCLCPP_ERROR(get_logger(), "Cannot activate: CAN transport is not open");
        return hardware_interface::CallbackReturn::ERROR;
    }

    MksClient client(*can_);
    std::vector<const JointMotorConfig*> attempted;
    const auto rollback = [&]() {
        bool confirmed = true;
        for (auto it = attempted.rbegin(); it != attempted.rend(); ++it) {
            const auto& joint = **it;
            try {
                const auto reply = client.transact(make_enable_frame(joint.motor_id, false),
                                                   std::chrono::milliseconds{can_timeout_ms_});
                const auto acknowledged =
                    reply ? parse_enable_reply(*reply, joint.motor_id) : std::nullopt;
                const auto state_reply =
                    client.transact(make_read_enabled_state_frame(joint.motor_id),
                                    std::chrono::milliseconds{can_timeout_ms_});
                const auto disabled = state_reply
                                          ? parse_enabled_state_reply(*state_reply, joint.motor_id)
                                          : std::nullopt;
                if (!acknowledged || !*acknowledged || !disabled || *disabled) {
                    confirmed = false;
                    RCLCPP_ERROR(get_logger(),
                                 "Rollback could not confirm joint '%s' (CAN ID %u) disabled",
                                 joint.joint_name.c_str(), joint.motor_id);
                }
            } catch (const std::exception& error) {
                confirmed = false;
                RCLCPP_ERROR(get_logger(), "Rollback failed for joint '%s' (CAN ID %u): %s",
                             joint.joint_name.c_str(), joint.motor_id, error.what());
            }
        }
        if (confirmed) {
            RCLCPP_WARN(get_logger(),
                        "Activation rollback confirmed all attempted motors disabled");
        }
    };
    std::vector<double> initial_positions;
    initial_positions.reserve(joints_.size());
    try {
        for (auto& joint : joints_) {
            attempted.push_back(&joint);
            const auto enable_reply = client.transact(make_enable_frame(joint.motor_id, true),
                                                      std::chrono::milliseconds{can_timeout_ms_});
            const auto enabled =
                enable_reply ? parse_enable_reply(*enable_reply, joint.motor_id) : std::nullopt;
            if (!enabled || !*enabled) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Activation failed for joint '%s' (CAN ID %u): enable was not accepted",
                    joint.joint_name.c_str(), joint.motor_id);
                rollback();
                return hardware_interface::CallbackReturn::ERROR;
            }

            const auto state_reply = client.transact(make_read_enabled_state_frame(joint.motor_id),
                                                     std::chrono::milliseconds{can_timeout_ms_});
            const auto state_enabled = state_reply
                                           ? parse_enabled_state_reply(*state_reply, joint.motor_id)
                                           : std::nullopt;
            if (!state_enabled || !*state_enabled) {
                RCLCPP_ERROR(
                    get_logger(),
                    "Activation failed for joint '%s' (CAN ID %u): enabled state was not confirmed",
                    joint.joint_name.c_str(), joint.motor_id);
                rollback();
                return hardware_interface::CallbackReturn::ERROR;
            }

            const auto pos_reply = client.transact(make_read_position_frame(joint.motor_id),
                                                   std::chrono::milliseconds{can_timeout_ms_});
            const auto counts = pos_reply ? parse_position_reply(*pos_reply) : std::nullopt;
            if (!counts) {
                RCLCPP_ERROR(get_logger(),
                             "Activation failed for joint '%s' (CAN ID %u): encoder feedback is "
                             "unavailable or invalid",
                             joint.joint_name.c_str(), joint.motor_id);
                rollback();
                return hardware_interface::CallbackReturn::ERROR;
            }
            initial_positions.push_back(
                motor_counts_to_joint_rad(*counts, joint.gear_ratio, joint.inverted));
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "Activation transaction failed: %s", error.what());
        rollback();
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (size_t index = 0; index < joints_.size(); ++index) {
        auto& joint = joints_[index];
        const double initial_pos_rad = initial_positions[index];
        const std::string pos_if = joint.joint_name + "/" + hardware_interface::HW_IF_POSITION;
        const std::string vel_if = joint.joint_name + "/" + hardware_interface::HW_IF_VELOCITY;
        if (has_state(pos_if)) {
            set_state(pos_if, initial_pos_rad);
        }
        if (has_state(vel_if)) {
            set_state(vel_if, 0.0);
        }
        if (has_command(pos_if)) {
            set_command(pos_if, initial_pos_rad);
        }
        if (has_command(vel_if)) {
            set_command(vel_if, 0.0);
        }

        // Seed last_target_counts so the first write() does not re-command the current position
        joint.last_target_counts =
            joint_rad_to_motor_counts(initial_pos_rad, joint.gear_ratio, joint.inverted);
    }

    return hardware_interface::CallbackReturn::SUCCESS;
} catch (const std::exception& error) {
    RCLCPP_ERROR(get_logger(), "CAN on_activate failed: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn ArctosInterface::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!can_) {
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    auto result = hardware_interface::CallbackReturn::SUCCESS;
    for (const auto& joint : joints_) {
        try {
            can_->send(make_enable_frame(joint.motor_id, false));
        } catch (const std::exception& error) {
            RCLCPP_ERROR(get_logger(), "Failed to send disable for '%s': %s",
                         joint.joint_name.c_str(), error.what());
            result = hardware_interface::CallbackReturn::ERROR;
        }
    }
    return result;
}

hardware_interface::return_type ArctosInterface::read(const rclcpp::Time& /*time*/,
                                                      const rclcpp::Duration& /*period*/) try {
    if (!can_) {
        return hardware_interface::return_type::ERROR;
    }

    MksClient client(*can_);
    for (const auto& joint : joints_) {
        const std::string pos_if = joint.joint_name + "/" + hardware_interface::HW_IF_POSITION;
        const std::string vel_if = joint.joint_name + "/" + hardware_interface::HW_IF_VELOCITY;

        // Query accumulated encoder position (command 31)
        if (has_state(pos_if)) {
            const auto reply = client.transact(make_read_position_frame(joint.motor_id),
                                               std::chrono::milliseconds{can_timeout_ms_});
            if (reply.has_value()) {
                const auto counts = parse_position_reply(*reply);
                if (counts.has_value()) {
                    set_state(pos_if,
                              motor_counts_to_joint_rad(*counts, joint.gear_ratio, joint.inverted));
                }
            }
        }

        // Query motor speed in RPM (command 32)
        if (has_state(vel_if)) {
            const auto reply = client.transact(make_read_speed_frame(joint.motor_id),
                                               std::chrono::milliseconds{can_timeout_ms_});
            if (reply.has_value()) {
                const auto rpm = parse_speed_reply(*reply);
                if (rpm.has_value()) {
                    set_state(vel_if,
                              motor_rpm_to_joint_rad_s(*rpm, joint.gear_ratio, joint.inverted));
                }
            }
        }
    }

    return hardware_interface::return_type::OK;
} catch (const std::exception& error) {
    RCLCPP_ERROR(get_logger(), "CAN read failed: %s", error.what());
    return hardware_interface::return_type::ERROR;
}

hardware_interface::return_type ArctosInterface::write(const rclcpp::Time& /*time*/,
                                                       const rclcpp::Duration& /*period*/) try {
    if (!can_) {
        return hardware_interface::return_type::ERROR;
    }

    for (auto& joint : joints_) {
        const std::string pos_if = joint.joint_name + "/" + hardware_interface::HW_IF_POSITION;
        const std::string vel_if = joint.joint_name + "/" + hardware_interface::HW_IF_VELOCITY;
        if (!has_command(pos_if)) {
            continue;
        }

        const double target_pos_rad = get_command<double>(pos_if);
        if (!std::isfinite(target_pos_rad)) {
            continue;
        }

        const int32_t target_counts =
            joint_rad_to_motor_counts(target_pos_rad, joint.gear_ratio, joint.inverted);

        // Skip sending redundant F5 frames when the target encoder count has not changed
        if (joint.last_target_counts.has_value() && *joint.last_target_counts == target_counts) {
            continue;
        }

        // Derive F5 speed from commanded velocity when available, otherwise use default_speed_rpm_
        uint16_t speed_rpm = default_speed_rpm_;
        if (has_command(vel_if)) {
            const double target_vel_rad_s = get_command<double>(vel_if);
            if (std::isfinite(target_vel_rad_s) && std::abs(target_vel_rad_s) > 1e-4) {
                speed_rpm = std::max<uint16_t>(
                    1, joint_rad_s_to_motor_rpm(target_vel_rad_s, joint.gear_ratio));
            }
        }

        can_->send(
            make_abs_position_frame(joint.motor_id, speed_rpm, acceleration_, target_counts));
        joint.last_target_counts = target_counts;
    }

    return hardware_interface::return_type::OK;
} catch (const std::exception& error) {
    RCLCPP_ERROR(get_logger(), "CAN write failed: %s", error.what());
    return hardware_interface::return_type::ERROR;
}

}  // namespace arctos_hardware_interface

// Register plugin under the name referenced in arctos_ros2_control.xacro
PLUGINLIB_EXPORT_CLASS(arctos_hardware_interface::ArctosInterface,
                       hardware_interface::SystemInterface)
