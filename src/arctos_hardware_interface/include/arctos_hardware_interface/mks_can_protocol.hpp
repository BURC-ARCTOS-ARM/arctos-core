#pragma once

#include <cstdint>
#include <optional>

#include "arctos_can/can_transport.hpp"

// MKS SERVO42D/57D CAN frame encoding, decoding, and joint-to-motor unit conversions
namespace arctos_hardware_interface {

// Full-turn encoder resolution for MKS SERVO42D/57D drivers (0x4000 counts per motor revolution)
constexpr double kEncoderCountsPerRev = 16384.0;

// Maximum magnitude of a signed 24-bit encoder target in F5 commands (~512 motor revolutions)
constexpr int32_t kMaxAbsEncoderCounts = 8388607;

// Maximum motor speed supported in SR_vFOC mode (RPM)
constexpr uint16_t kMaxMotorSpeedRpm = 3000;

// Compute the 8-bit MKS checksum: (can_id + sum(data[0..payload_len-1])) & 0xFF
// Parameters: can_id is the driver ID; data points to payload bytes before the checksum;
// payload_len is the byte count excluding the checksum
// Returns: low 8 bits of the sum
uint8_t compute_checksum(uint16_t can_id, const uint8_t* data, uint8_t payload_len);

// Validate DLC bounds (2-8) and check that the final byte matches the MKS checksum
// Parameters: frame is the received or constructed CAN frame
// Returns: true if the frame length and checksum are valid
bool verify_checksum(const arctos_can::CanFrame& frame);

// Enforce the reply lengths characterized by the existing position and speed decoders.
bool matches_mks_reply(const arctos_can::CanFrame& frame, uint32_t can_id, uint8_t command);

// Decode the documented F3 enable/disable acknowledgement (status 0 or 1).
std::optional<bool> parse_enable_reply(const arctos_can::CanFrame& frame, uint16_t can_id);

// Decode the documented 3A enabled-state query response.
std::optional<bool> parse_enabled_state_reply(const arctos_can::CanFrame& frame, uint16_t can_id);

// Build command F3 to enable or disable the motor driver
// Parameters: can_id is the driver ID; enable is true to energize the motor, false to disable
// Returns: 3-byte CAN frame
arctos_can::CanFrame make_enable_frame(uint16_t can_id, bool enable);

// Build command 31 to request the driver's accumulated encoder position
// Parameters: can_id is the driver ID
// Returns: 2-byte CAN frame
arctos_can::CanFrame make_read_position_frame(uint16_t can_id);

// Build command 32 to request the driver's current speed in RPM
// Parameters: can_id is the driver ID
// Returns: 2-byte CAN frame
arctos_can::CanFrame make_read_speed_frame(uint16_t can_id);

// Build command 3A to query the driver's actual enabled state.
arctos_can::CanFrame make_read_enabled_state_frame(uint16_t can_id);

// Build command 92 to define the motor's current position as zero
// Parameters: can_id is the driver ID
// Returns: 2-byte CAN frame
arctos_can::CanFrame make_set_zero_frame(uint16_t can_id);

// Build command F7 (priority mode) to emergency-stop the motor at any current setting
// Parameters: can_id is the driver ID
// Returns: 3-byte CAN frame
arctos_can::CanFrame make_emergency_stop_frame(uint16_t can_id);

// Build command F5 to move to an absolute encoder position
// Parameters: can_id is the driver ID; speed_rpm is clamped to [0, kMaxMotorSpeedRpm];
// acceleration is 0-255 (0 disables ramping); target_counts is clamped to +/-kMaxAbsEncoderCounts
// Returns: 8-byte CAN frame
arctos_can::CanFrame make_abs_position_frame(uint16_t can_id, uint16_t speed_rpm,
                                             uint8_t acceleration, int32_t target_counts);

// Decode a reply to command 31 containing a big-endian signed 48-bit encoder count
// Parameters: frame is the received CAN frame
// Returns: signed encoder counts, or std::nullopt if command code, DLC, or checksum is invalid
std::optional<int64_t> parse_position_reply(const arctos_can::CanFrame& frame);

// Decode a reply to command 32 containing a big-endian signed 16-bit motor speed
// Parameters: frame is the received CAN frame
// Returns: signed speed in RPM, or std::nullopt if command code, DLC, or checksum is invalid
std::optional<int16_t> parse_speed_reply(const arctos_can::CanFrame& frame);

// Convert a joint angle in radians to signed motor encoder counts
// Parameters: joint_pos_rad is the joint angle; gear_ratio is motor revs per joint rev;
// inverted flips motor direction when true
// Returns: encoder counts clamped to the F5 int24 range
int32_t joint_rad_to_motor_counts(double joint_pos_rad, double gear_ratio, bool inverted);

// Convert signed motor encoder counts to a joint angle in radians
// Parameters: encoder_counts is the int48 count from command 31; gear_ratio is motor revs per
// joint rev; inverted flips sign when true
// Returns: joint angle in radians (0.0 if gear_ratio is 0)
double motor_counts_to_joint_rad(int64_t encoder_counts, double gear_ratio, bool inverted);

// Convert a joint angular velocity in rad/s to an unsigned motor speed in RPM for F5 commands
// Parameters: joint_vel_rad_s is the joint speed; gear_ratio is motor revs per joint rev
// Returns: motor speed in RPM clamped to [0, kMaxMotorSpeedRpm]
uint16_t joint_rad_s_to_motor_rpm(double joint_vel_rad_s, double gear_ratio);

// Convert signed motor speed in RPM to joint angular velocity in rad/s
// Parameters: motor_rpm is the signed speed from command 32; gear_ratio is motor revs per
// joint rev; inverted flips sign when true
// Returns: joint angular velocity in rad/s (0.0 if gear_ratio is 0)
double motor_rpm_to_joint_rad_s(int16_t motor_rpm, double gear_ratio, bool inverted);

}  // namespace arctos_hardware_interface
