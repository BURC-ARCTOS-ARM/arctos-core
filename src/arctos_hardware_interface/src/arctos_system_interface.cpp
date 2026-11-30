#include "arctos_hardware_interface/arctos_system_interface.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include "arctos_hardware_interface/mks_can_protocol.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace arctos_hardware_interface {

namespace {
// Command bytes used to match MKS replies in transact()
constexpr uint8_t kCmdReadPosition = 0x31;
constexpr uint8_t kCmdReadSpeed = 0x32;
constexpr uint8_t kCmdEnable = 0xF3;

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
}  // namespace

hardware_interface::CallbackReturn ArctosInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    // Read top-level hardware parameters from the URDF <hardware> block
    can_interface_ = get_param_or(info_.hardware_parameters, "can_interface", "can0");
    try {
        can_timeout_ms_ =
            std::stoi(get_param_or(info_.hardware_parameters, "can_timeout_ms", "20"));
        default_speed_rpm_ = static_cast<uint16_t>(
            std::stoi(get_param_or(info_.hardware_parameters, "default_speed_rpm", "300")));
        acceleration_ = static_cast<uint8_t>(
            std::stoi(get_param_or(info_.hardware_parameters, "acceleration", "10")));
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
            cfg.motor_id = static_cast<uint16_t>(
                std::stoi(get_param_or(joint_info.parameters, "motor_id", std::to_string(i + 1))));
            cfg.gear_ratio = std::stod(get_param_or(joint_info.parameters, "gear_ratio", "1.0"));
            cfg.inverted = parse_bool(get_param_or(joint_info.parameters, "inverted", "false"));
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "Invalid parameter for joint '%s': %s",
                         joint_info.name.c_str(), e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }

        if (cfg.motor_id == 0 || cfg.motor_id > 2047) {
            RCLCPP_ERROR(get_logger(), "Joint '%s' has out-of-range motor_id %u (valid: 1-2047)",
                         cfg.joint_name.c_str(), cfg.motor_id);
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (cfg.gear_ratio <= 0.0) {
            RCLCPP_ERROR(get_logger(), "Joint '%s' must have positive gear_ratio (got %.3f)",
                         cfg.joint_name.c_str(), cfg.gear_ratio);
            return hardware_interface::CallbackReturn::ERROR;
        }
        joints_.push_back(cfg);
    }

    RCLCPP_INFO(get_logger(), "Initialized ArctosInterface on '%s' with %zu joints",
                can_interface_.c_str(), joints_.size());
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArctosInterface::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!can_.open(can_interface_)) {
        RCLCPP_ERROR(get_logger(), "Failed to open CAN interface '%s': %s", can_interface_.c_str(),
                     can_.last_error().c_str());
        return hardware_interface::CallbackReturn::ERROR;
    }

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

    RCLCPP_INFO(get_logger(), "Opened SocketCAN interface '%s'", can_interface_.c_str());
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArctosInterface::on_cleanup(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    can_.close();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArctosInterface::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (!can_.is_open()) {
        RCLCPP_ERROR(get_logger(), "Cannot activate: CAN interface is not open");
        return hardware_interface::CallbackReturn::ERROR;
    }

    for (auto& joint : joints_) {
        // Energize each motor driver before accepting trajectory commands
        const auto enable_reply =
            can_.transact(make_enable_frame(joint.motor_id, true), kCmdEnable, can_timeout_ms_);
        if (!enable_reply.has_value()) {
            RCLCPP_WARN(get_logger(), "No enable reply from joint '%s' (CAN ID %u)",
                        joint.joint_name.c_str(), joint.motor_id);
        }

        // Read initial position so command matches current physical angle (prevents startup jump)
        double initial_pos_rad = 0.0;
        const auto pos_reply = can_.transact(make_read_position_frame(joint.motor_id),
                                             kCmdReadPosition, can_timeout_ms_);
        if (pos_reply.has_value()) {
            const auto counts = parse_position_reply(*pos_reply);
            if (counts.has_value()) {
                initial_pos_rad =
                    motor_counts_to_joint_rad(*counts, joint.gear_ratio, joint.inverted);
            }
        }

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
}

hardware_interface::CallbackReturn ArctosInterface::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
    if (can_.is_open()) {
        for (const auto& joint : joints_) {
            can_.send(make_enable_frame(joint.motor_id, false));
        }
    }
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type ArctosInterface::read(const rclcpp::Time& /*time*/,
                                                      const rclcpp::Duration& /*period*/) {
    if (!can_.is_open()) {
        return hardware_interface::return_type::ERROR;
    }

    for (const auto& joint : joints_) {
        const std::string pos_if = joint.joint_name + "/" + hardware_interface::HW_IF_POSITION;
        const std::string vel_if = joint.joint_name + "/" + hardware_interface::HW_IF_VELOCITY;

        // Query accumulated encoder position (command 31)
        if (has_state(pos_if)) {
            const auto reply = can_.transact(make_read_position_frame(joint.motor_id),
                                             kCmdReadPosition, can_timeout_ms_);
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
            const auto reply = can_.transact(make_read_speed_frame(joint.motor_id), kCmdReadSpeed,
                                             can_timeout_ms_);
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
}

hardware_interface::return_type ArctosInterface::write(const rclcpp::Time& /*time*/,
                                                       const rclcpp::Duration& /*period*/) {
    if (!can_.is_open()) {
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

        const MksCanFrame cmd =
            make_abs_position_frame(joint.motor_id, speed_rpm, acceleration_, target_counts);
        if (!can_.send(cmd)) {
            RCLCPP_ERROR(get_logger(), "Failed to send F5 command for joint '%s': %s",
                         joint.joint_name.c_str(), can_.last_error().c_str());
            return hardware_interface::return_type::ERROR;
        }
        joint.last_target_counts = target_counts;
    }

    return hardware_interface::return_type::OK;
}

}  // namespace arctos_hardware_interface

// Register plugin under the name referenced in arctos_ros2_control.xacro
PLUGINLIB_EXPORT_CLASS(arctos_hardware_interface::ArctosInterface,
                       hardware_interface::SystemInterface)
