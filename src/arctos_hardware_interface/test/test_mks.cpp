#include <gtest/gtest.h>

#include <algorithm>
#include <deque>
#include <functional>
#include <numbers>
#include <stdexcept>
#include <system_error>
#include <vector>

#include "arctos_hardware_interface/mks_can_protocol.hpp"
#include "arctos_hardware_interface/mks_client.hpp"

namespace arctos_hardware_interface {
namespace {
using arctos_can::CanFrame;
using namespace std::chrono_literals;

std::vector<uint8_t> payload(const CanFrame& frame) {
    return {frame.data.begin(), frame.data.begin() + frame.dlc};
}

CanFrame reply(uint16_t id, const std::vector<uint8_t>& bytes) {
    CanFrame frame{.arbitration_id = id, .dlc = static_cast<uint8_t>(bytes.size() + 1)};
    std::copy(bytes.begin(), bytes.end(), frame.data.begin());
    frame.data[bytes.size()] = compute_checksum(id, frame.data.data(), bytes.size());
    return frame;
}

TEST(MksProtocol, CharacterizesCommandBytes) {
    EXPECT_EQ(make_enable_frame(1, true).arbitration_id, 1U);
    EXPECT_EQ(payload(make_enable_frame(1, true)), (std::vector<uint8_t>{0xf3, 1, 0xf5}));
    EXPECT_EQ(payload(make_enable_frame(1, false)), (std::vector<uint8_t>{0xf3, 0, 0xf4}));
    EXPECT_EQ(payload(make_read_position_frame(1)), (std::vector<uint8_t>{0x31, 0x32}));
    EXPECT_EQ(payload(make_read_speed_frame(2)), (std::vector<uint8_t>{0x32, 0x34}));
    EXPECT_EQ(payload(make_read_enabled_state_frame(2)), (std::vector<uint8_t>{0x3a, 0x3c}));
    EXPECT_EQ(payload(make_set_zero_frame(1)), (std::vector<uint8_t>{0x92, 0x93}));
    // Manufacturer manual V1.0.9 §9.2.3: parameterless F7, checksum 01 + F7 = F8.
    EXPECT_EQ(payload(make_emergency_stop_frame(1)), (std::vector<uint8_t>{0xf7, 0xf8}));
    EXPECT_EQ(payload(make_abs_position_frame(1, 300, 10, -2)),
              (std::vector<uint8_t>{0xf5, 1, 0x2c, 10, 0xff, 0xff, 0xfe, 0x29}));
    EXPECT_EQ(payload(make_abs_position_frame(0x7ff, 65535, 0, 9000000)),
              (std::vector<uint8_t>{0xf5, 0x0b, 0xb8, 0, 0x7f, 0xff, 0xff, 0x34}));
    EXPECT_EQ(payload(make_abs_position_frame(1, 0, 0, -9000000)),
              (std::vector<uint8_t>{0xf5, 0, 0, 0, 0x80, 0, 1, 0x77}));
}

TEST(MksProtocol, ParsesEnableAcknowledgementAndEnabledState) {
    const auto enabled_ack = reply(1, {0xf3, 1});
    const auto rejected_ack = reply(1, {0xf3, 0});
    const auto enabled_state = reply(1, {0x3a, 1});
    EXPECT_EQ(parse_enable_reply(enabled_ack, 1), true);
    EXPECT_EQ(parse_enable_reply(rejected_ack, 1), false);
    EXPECT_EQ(parse_enabled_state_reply(enabled_state, 1), true);
    EXPECT_FALSE(parse_enable_reply(enabled_ack, 2));
    EXPECT_FALSE(parse_enable_reply(reply(1, {0xf3, 2}), 1));
    EXPECT_FALSE(parse_enable_reply(reply(1, {0xf3}), 1));
}

TEST(MksProtocol, CharacterizesSignedDecodingAndValidation) {
    const CanFrame minus_two{
        .arbitration_id = 1, .dlc = 8, .data = {0x31, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe, 0x2b}};
    EXPECT_TRUE(verify_checksum(minus_two));
    EXPECT_EQ(parse_position_reply(minus_two), -2);
    EXPECT_EQ(parse_position_reply(reply(1, {0x31, 0x80, 0, 0, 0, 0, 0})), -(1LL << 47));
    EXPECT_EQ(parse_position_reply(reply(1, {0x31, 0x7f, 0xff, 0xff, 0xff, 0xff, 0xff})),
              (1LL << 47) - 1);
    EXPECT_EQ(parse_speed_reply(reply(1, {0x32, 0x80, 0})), -32768);
    EXPECT_EQ(parse_speed_reply(reply(1, {0x32, 0x7f, 0xff})), 32767);
    EXPECT_FALSE(parse_speed_reply(reply(1, {0x32, 0xff})));
    auto invalid = minus_two;
    invalid.data[7] ^= 1;
    EXPECT_FALSE(parse_position_reply(invalid));
    invalid = minus_two;
    invalid.is_extended_id = true;
    EXPECT_FALSE(verify_checksum(invalid));
    invalid = minus_two;
    invalid.arbitration_id = 0x801;
    EXPECT_FALSE(verify_checksum(invalid));
}

TEST(MksProtocol, CharacterizesJointConversions) {
    constexpr double pi = std::numbers::pi;
    EXPECT_EQ(joint_rad_to_motor_counts(pi, 2.0, false), 16384);
    EXPECT_EQ(joint_rad_to_motor_counts(pi, 2.0, true), -16384);
    EXPECT_EQ(joint_rad_to_motor_counts(5000.0, 2.0, false), kMaxAbsEncoderCounts);
    EXPECT_NEAR(motor_counts_to_joint_rad(-16384, 2.0, true), pi, 1e-12);
    EXPECT_EQ(joint_rad_s_to_motor_rpm(-pi, 2.0), 60);
    EXPECT_EQ(joint_rad_s_to_motor_rpm(1000.0, 2.0), kMaxMotorSpeedRpm);
    EXPECT_NEAR(motor_rpm_to_joint_rad_s(-60, 2.0, true), pi, 1e-12);
    EXPECT_EQ(motor_counts_to_joint_rad(16384, 0.0, false), 0.0);
}

class ScriptedTransport : public arctos_can::CanTransport {
   public:
    void send(const CanFrame& frame) override {
        if (closed) {
            throw std::logic_error("closed");
        }
        if (fail_send) {
            throw std::system_error(std::make_error_code(std::errc::broken_pipe));
        }
        sent.push_back(frame);
    }
    std::optional<CanFrame> receive(std::chrono::milliseconds timeout) override {
        waits.push_back(timeout);
        return next(timeout);
    }
    void close() noexcept override {
        closed = true;
    }

    bool fail_send = false;
    bool closed = false;
    std::vector<CanFrame> sent;
    std::vector<std::chrono::milliseconds> waits;
    std::function<std::optional<CanFrame>(std::chrono::milliseconds)> next;
};

TEST(MksTransactions, RejectsUnrelatedInvalidAndWrongLengthBeforeAcceptingReply) {
    ScriptedTransport transport;
    MksClient::Clock::time_point now;
    MksClient client(transport, [&] { return now; });
    auto extended = reply(1, {0x32, 0, 7});
    extended.is_extended_id = true;
    auto corrupt = reply(1, {0x32, 0, 7});
    corrupt.data[3] ^= 1;
    std::deque<CanFrame> traffic{
        reply(2, {0x32, 0, 7}),
        reply(1, {0x31, 0, 0, 0, 0, 0, 0}),
        extended,
        reply(1, {0x32}),
        corrupt,
        reply(1, {0x32, 0, 7}),
    };
    transport.next = [&](auto) {
        now += 1ms;
        const auto next = traffic.front();
        traffic.pop_front();
        return next;
    };
    const auto result = client.transact(make_read_speed_frame(1), 8ms);
    ASSERT_TRUE(result);
    EXPECT_EQ(parse_speed_reply(*result), 7);
    ASSERT_EQ(transport.sent.size(), 1U);
    EXPECT_EQ(payload(transport.sent.front()), (std::vector<uint8_t>{0x32, 0x33}));
    EXPECT_EQ(transport.waits, (std::vector{8ms, 7ms, 6ms, 5ms, 4ms, 3ms}));
}

TEST(MksTransactions, ContinuousMalformedTrafficCannotExtendDeadline) {
    ScriptedTransport transport;
    MksClient::Clock::time_point now;
    MksClient client(transport, [&] { return now; });
    transport.next = [&](auto) {
        now += 750us;
        return CanFrame{.arbitration_id = 1, .dlc = 9};
    };
    EXPECT_FALSE(client.transact(make_read_position_frame(1), 2ms));
    EXPECT_EQ(transport.waits, (std::vector{2ms, 2ms, 1ms}));
    EXPECT_EQ(now.time_since_epoch(), 2250us);
}

TEST(MksTransactions, RejectsResponseAfterDeadlineAndIgnoresDelayedDuplicateOfOtherCommand) {
    ScriptedTransport transport;
    MksClient::Clock::time_point now;
    MksClient client(transport, [&] { return now; });
    const auto delayed = reply(1, {0x32, 0, 7});
    transport.next = [&](auto) {
        now += 1500us;
        return delayed;
    };
    EXPECT_FALSE(client.transact(make_read_speed_frame(1), 1ms));
    std::deque<CanFrame> traffic{
        delayed,
        delayed,
        reply(1, {0x31, 0, 0, 0, 0, 0, 9}),
    };
    transport.next = [&](auto) {
        now += 100us;
        const auto next = traffic.front();
        traffic.pop_front();
        return next;
    };
    const auto result = client.transact(make_read_position_frame(1), 1ms);
    ASSERT_TRUE(result);
    EXPECT_EQ(parse_position_reply(*result), 9);
    EXPECT_TRUE(traffic.empty());
}

TEST(MksTransactions, SameIdAndCommandCannotDistinguishAStaleReply) {
    ScriptedTransport transport;
    MksClient::Clock::time_point now;
    MksClient client(transport, [&] { return now; });
    const auto request = make_read_speed_frame(1);
    transport.next = [&](auto remaining) -> std::optional<CanFrame> {
        now += remaining;
        return std::nullopt;
    };
    ASSERT_FALSE(client.transact(request, 5ms));
    // The previous response arrives before the new response to an identical request.
    transport.next = [&](auto) {
        now += 1ms;
        return reply(1, {0x32, 0, 7});
    };
    const auto indistinguishable = client.transact(request, 5ms);
    ASSERT_TRUE(indistinguishable);
    EXPECT_EQ(parse_speed_reply(*indistinguishable), 7);
}

TEST(MksTransactions, KeepsTimeoutSocketAndLifecycleFailuresDistinct) {
    ScriptedTransport transport;
    MksClient client(transport);
    const auto request = make_read_speed_frame(1);
    transport.next = [](auto) -> std::optional<CanFrame> { return std::nullopt; };
    EXPECT_FALSE(client.transact(request, 30ms));
    transport.next = [](auto) -> std::optional<CanFrame> {
        throw std::system_error(std::make_error_code(std::errc::network_down));
    };
    EXPECT_THROW(client.transact(request, 30ms), std::system_error);
    transport.fail_send = true;
    EXPECT_THROW(client.transact(request, 30ms), std::system_error);
    transport.close();
    EXPECT_THROW(client.transact(request, 30ms), std::logic_error);
    EXPECT_THROW(client.transact(request, 0ms), std::invalid_argument);
    EXPECT_THROW(client.transact(make_read_speed_frame(0), 30ms), std::invalid_argument);
}

}  // namespace
}  // namespace arctos_hardware_interface
