#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "arctos_can/can_transport.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

// ros2_control SystemInterface plugin for the Arctos arm
namespace arctos_hardware_interface {

// Per-joint configuration and cached state parsed from the URDF <ros2_control> block
struct JointMotorConfig {
    std::string joint_name;                     // URDF joint name (for example, "X_joint")
    uint16_t motor_id{1};                       // MKS CAN ID (1-2047)
    double gear_ratio{1.0};                     // Motor revolutions per joint revolution
    bool inverted{false};                       // Flip motor direction relative to URDF axis
    std::optional<int32_t> last_target_counts;  // Last F5 count sent to avoid redundant bus writes
    uint32_t position_missed_reads{0};
    uint32_t speed_missed_reads{0};
};

struct TransportConfiguration;

// Hardware interface connecting ros2_control to MKS SERVO42D/57D drivers.
class ArctosInterface : public hardware_interface::SystemInterface {
   public:
    ArctosInterface();
    ~ArctosInterface() override;

    // Parse hardware and per-joint parameters from the URDF <ros2_control> description
    // Parameters: params contains HardwareInfo and node context provided by controller_manager
    // Returns: SUCCESS if all required joint parameters are valid, ERROR otherwise
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams& params) override;

    // Open the configured CAN transport
    // Parameters: previous_state is the prior lifecycle state
    // Returns: SUCCESS if the transport opens, ERROR otherwise
    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    // Release the CAN transport
    // Parameters: previous_state is the prior lifecycle state
    // Returns: SUCCESS
    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;

    hardware_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State& previous_state) override;

    // Enable all motors, read their current positions, and sync commands to avoid startup jumps
    // Parameters: previous_state is the prior lifecycle state
    // Returns: ERROR unless every motor acknowledges enablement and returns valid position state.
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;

    // Disable all motors on the CAN bus
    // Parameters: previous_state is the prior lifecycle state
    // Returns: SUCCESS
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;

    // Poll encoder position (31) and speed (32) for each joint and update ros2_control state
    // Parameters: time is current control time; period is elapsed cycle duration
    // Returns: OK on success, ERROR if the CAN socket is closed
    hardware_interface::return_type read(const rclcpp::Time& time,
                                         const rclcpp::Duration& period) override;

    // Convert commanded joint positions and optional velocities into MKS F5 CAN frames
    // Parameters: time is current control time; period is elapsed cycle duration
    // Returns: OK on success, ERROR if the CAN socket is closed or a write fails
    hardware_interface::return_type write(const rclcpp::Time& time,
                                          const rclcpp::Duration& period) override;

   private:
    std::unique_ptr<arctos_can::CanTransport> can_;
    std::unique_ptr<TransportConfiguration> transport_config_;
    int can_timeout_ms_{20};  // Per-query CAN reply timeout in milliseconds
    uint32_t feedback_failure_limit_{3};
    uint16_t default_speed_rpm_{300};  // Fallback F5 speed when no velocity command is provided
    uint8_t acceleration_{10};         // MKS ramp rate (0-255; 0 disables ramping)
    std::vector<JointMotorConfig> joints_;  // Ordered list of configured joints

    hardware_interface::CallbackReturn disable_all_motors(const char* lifecycle_event);
};

}  // namespace arctos_hardware_interface
