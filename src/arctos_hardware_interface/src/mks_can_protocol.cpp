#include "arctos_hardware_interface/mks_can_protocol.hpp"

#include <algorithm>
#include <cmath>

namespace arctos_hardware_interface {

namespace {
// Radians per full revolution
constexpr double kTwoPi = 6.28318530717958647692;

// MKS SERVO42D/57D CAN command codes (firmware V1.0.9)
constexpr uint8_t kCmdReadPosition = 0x31;
constexpr uint8_t kCmdReadSpeed = 0x32;
constexpr uint8_t kCmdSetZero = 0x92;
constexpr uint8_t kCmdEnable = 0xF3;
constexpr uint8_t kCmdAbsPosition = 0xF5;
constexpr uint8_t kCmdEmergencyStop = 0xF7;
}  // namespace

uint8_t compute_checksum(uint16_t can_id, const uint8_t* data, uint8_t payload_len) {
    // MKS checksum includes the 11-bit CAN ID plus every data byte before the checksum
    uint32_t sum = can_id;
    for (uint8_t i = 0; i < payload_len; ++i) {
        sum += data[i];
    }
    return static_cast<uint8_t>(sum & 0xFFu);
}

bool verify_checksum(const arctos_can::CanFrame& frame) {
    // Every valid MKS frame has at least a command code and a checksum byte
    if (!arctos_can::is_valid_frame(frame) || frame.is_extended_id || frame.dlc < 2) {
        return false;
    }
    const uint8_t expected = compute_checksum(static_cast<uint16_t>(frame.arbitration_id),
                                              frame.data.data(), frame.dlc - 1);
    return frame.data[frame.dlc - 1] == expected;
}

bool matches_mks_reply(const arctos_can::CanFrame& frame, uint32_t can_id, uint8_t command) {
    return frame.arbitration_id == can_id && frame.data[0] == command &&
           (command != kCmdReadPosition || frame.dlc == 8) &&
           (command != kCmdReadSpeed || frame.dlc == 4) && verify_checksum(frame);
}

namespace {
std::optional<bool> parse_boolean_status(const arctos_can::CanFrame& frame, uint16_t can_id,
                                         uint8_t command) {
    if (frame.arbitration_id != can_id || frame.is_extended_id || frame.dlc != 3 ||
        frame.data[0] != command || frame.data[1] > 1 || !verify_checksum(frame)) {
        return std::nullopt;
    }
    return frame.data[1] == 1;
}
}  // namespace

std::optional<bool> parse_enable_reply(const arctos_can::CanFrame& frame, uint16_t can_id) {
    return parse_boolean_status(frame, can_id, 0xf3);
}

std::optional<bool> parse_enabled_state_reply(const arctos_can::CanFrame& frame, uint16_t can_id) {
    return parse_boolean_status(frame, can_id, 0x3a);
}

arctos_can::CanFrame make_enable_frame(uint16_t can_id, bool enable) {
    // Layout: [F3, 01|00, checksum]
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 3;
    frame.data[0] = kCmdEnable;
    frame.data[1] = enable ? 0x01 : 0x00;
    frame.data[2] = compute_checksum(can_id, frame.data.data(), 2);
    return frame;
}

arctos_can::CanFrame make_read_position_frame(uint16_t can_id) {
    // Layout: [31, checksum]
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 2;
    frame.data[0] = kCmdReadPosition;
    frame.data[1] = compute_checksum(can_id, frame.data.data(), 1);
    return frame;
}

arctos_can::CanFrame make_read_speed_frame(uint16_t can_id) {
    // Layout: [32, checksum]
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 2;
    frame.data[0] = kCmdReadSpeed;
    frame.data[1] = compute_checksum(can_id, frame.data.data(), 1);
    return frame;
}

arctos_can::CanFrame make_read_enabled_state_frame(uint16_t can_id) {
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 2;
    frame.data[0] = 0x3a;
    frame.data[1] = compute_checksum(can_id, frame.data.data(), 1);
    return frame;
}

arctos_can::CanFrame make_set_zero_frame(uint16_t can_id) {
    // Layout: [92, checksum]
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 2;
    frame.data[0] = kCmdSetZero;
    frame.data[1] = compute_checksum(can_id, frame.data.data(), 1);
    return frame;
}

arctos_can::CanFrame make_emergency_stop_frame(uint16_t can_id) {
    // Layout: [F7, 01, checksum] (01 requests priority stop regardless of current limit)
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 3;
    frame.data[0] = kCmdEmergencyStop;
    frame.data[1] = 0x01;
    frame.data[2] = compute_checksum(can_id, frame.data.data(), 2);
    return frame;
}

arctos_can::CanFrame make_abs_position_frame(uint16_t can_id, uint16_t speed_rpm,
                                             uint8_t acceleration, int32_t target_counts) {
    // Clamp speed and 24-bit target to protocol limits before packing
    const uint16_t clamped_speed = std::min(speed_rpm, kMaxMotorSpeedRpm);
    const int32_t clamped_counts =
        std::clamp(target_counts, -kMaxAbsEncoderCounts, kMaxAbsEncoderCounts);
    const uint32_t raw_counts = static_cast<uint32_t>(clamped_counts) & 0xFFFFFFu;

    // Layout: [F5, speed_hi, speed_lo, acc, pos_b2, pos_b1, pos_b0, checksum]
    arctos_can::CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = 8;
    frame.data[0] = kCmdAbsPosition;
    frame.data[1] = static_cast<uint8_t>((clamped_speed >> 8) & 0xFFu);
    frame.data[2] = static_cast<uint8_t>(clamped_speed & 0xFFu);
    frame.data[3] = acceleration;
    frame.data[4] = static_cast<uint8_t>((raw_counts >> 16) & 0xFFu);
    frame.data[5] = static_cast<uint8_t>((raw_counts >> 8) & 0xFFu);
    frame.data[6] = static_cast<uint8_t>(raw_counts & 0xFFu);
    frame.data[7] = compute_checksum(can_id, frame.data.data(), 7);
    return frame;
}

std::optional<int64_t> parse_position_reply(const arctos_can::CanFrame& frame) {
    // Reply layout: [31, b5, b4, b3, b2, b1, b0, checksum]
    if (!matches_mks_reply(frame, frame.arbitration_id, kCmdReadPosition)) {
        return std::nullopt;
    }

    // Assemble the 6 big-endian payload bytes into the low 48 bits
    uint64_t raw = 0;
    for (int i = 1; i <= 6; ++i) {
        raw = (raw << 8) | static_cast<uint64_t>(frame.data[i]);
    }
    // Sign-extend bit 47 to fill bits 48-63 for negative two's complement counts
    if ((raw & 0x800000000000ULL) != 0) {
        raw |= 0xFFFF000000000000ULL;
    }
    return static_cast<int64_t>(raw);
}

std::optional<int16_t> parse_speed_reply(const arctos_can::CanFrame& frame) {
    // Reply layout: [32, speed_hi, speed_lo, checksum]
    if (!matches_mks_reply(frame, frame.arbitration_id, kCmdReadSpeed)) {
        return std::nullopt;
    }

    // Reconstruct big-endian signed 16-bit RPM value
    const uint16_t raw =
        (static_cast<uint16_t>(frame.data[1]) << 8) | static_cast<uint16_t>(frame.data[2]);
    return static_cast<int16_t>(raw);
}

int32_t joint_rad_to_motor_counts(double joint_pos_rad, double gear_ratio, bool inverted) {
    const double sign = inverted ? -1.0 : 1.0;
    // Convert joint radians to motor revolutions, then to encoder counts
    const double motor_revs = (joint_pos_rad * sign * gear_ratio) / kTwoPi;
    const double counts = std::llround(motor_revs * kEncoderCountsPerRev);
    const double clamped = std::clamp(counts, static_cast<double>(-kMaxAbsEncoderCounts),
                                      static_cast<double>(kMaxAbsEncoderCounts));
    return static_cast<int32_t>(clamped);
}

double motor_counts_to_joint_rad(int64_t encoder_counts, double gear_ratio, bool inverted) {
    if (gear_ratio == 0.0) {
        return 0.0;
    }
    const double sign = inverted ? -1.0 : 1.0;
    // Convert encoder counts to motor revolutions, then divide by gear ratio for joint radians
    const double motor_revs = static_cast<double>(encoder_counts) / kEncoderCountsPerRev;
    return (motor_revs * kTwoPi / gear_ratio) * sign;
}

uint16_t joint_rad_s_to_motor_rpm(double joint_vel_rad_s, double gear_ratio) {
    // F5 speed is an unsigned magnitude in RPM (direction comes from the target position)
    const double motor_rpm = std::abs(joint_vel_rad_s) * std::abs(gear_ratio) * (60.0 / kTwoPi);
    const double clamped = std::clamp(motor_rpm, 0.0, static_cast<double>(kMaxMotorSpeedRpm));
    return static_cast<uint16_t>(std::llround(clamped));
}

double motor_rpm_to_joint_rad_s(int16_t motor_rpm, double gear_ratio, bool inverted) {
    if (gear_ratio == 0.0) {
        return 0.0;
    }
    const double sign = inverted ? -1.0 : 1.0;
    // Convert motor RPM to motor rad/s, then divide by gear ratio for joint rad/s
    const double motor_rad_s = static_cast<double>(motor_rpm) * (kTwoPi / 60.0);
    return (motor_rad_s / gear_ratio) * sign;
}

}  // namespace arctos_hardware_interface
