#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

#include "arctos_can/wire.hpp"

namespace arctos_can {
namespace {

TEST(VirtualCanWire, MatchesPythonGoldenVectors) {
    const std::array<CanFrame, 4> frames{{
        {.arbitration_id = 1, .dlc = 2, .data = {0x31, 0x32}},
        {.arbitration_id = 0x123, .dlc = 1, .data = {0xab}, .is_extended_id = true},
        {.arbitration_id = 0x1fffffff, .is_extended_id = true},
        {.arbitration_id = 0x7ff, .dlc = 8, .data = {0, 1, 2, 3, 4, 5, 6, 7}},
    }};
    const std::array<WireFrame, 4> vectors{{
        {3, 0, 0, 0, 1, 2, 0x31, 0x32},
        {3, 0x80, 0, 1, 0x23, 1, 0xab},
        {3, 0x9f, 0xff, 0xff, 0xff, 0},
        {3, 0, 0, 7, 0xff, 8, 0, 1, 2, 3, 4, 5, 6, 7},
    }};
    for (std::size_t index = 0; index < frames.size(); ++index) {
        const auto& expected = frames[index];
        EXPECT_EQ(encode_frame(expected), vectors[index]);
        const auto decoded = decode_frame(vectors[index]);
        ASSERT_TRUE(decoded);
        EXPECT_EQ(decoded->arbitration_id, expected.arbitration_id);
        EXPECT_EQ(decoded->is_extended_id, expected.is_extended_id);
        EXPECT_EQ(decoded->dlc, expected.dlc);
        EXPECT_EQ(decoded->data, expected.data);
    }
}

TEST(VirtualCanWire, RejectsMalformedDatagramsAndOutboundFrames) {
    const std::vector<std::vector<std::uint8_t>> invalid{
        {},
        {3},
        std::vector<std::uint8_t>(13, 3),
        std::vector<std::uint8_t>(15, 3),
    };
    for (const auto& datagram : invalid) {
        EXPECT_FALSE(decode_frame(datagram));
    }
    const std::array<WireFrame, 6> malformed{{
        {1},
        {3, 0, 0, 0, 1, 9},
        {3, 0x20},
        {3, 0x40},
        {3, 0xa0},
        {3, 0, 0, 8, 0},
    }};
    for (const auto& datagram : malformed) {
        EXPECT_FALSE(decode_frame(datagram));
    }
    EXPECT_THROW(encode_frame((CanFrame{.arbitration_id = 0x800})), std::invalid_argument);
    EXPECT_THROW(encode_frame((CanFrame{.arbitration_id = 0x20000000, .is_extended_id = true})),
                 std::invalid_argument);
    EXPECT_THROW(encode_frame((CanFrame{.dlc = 9})), std::invalid_argument);
}

}  // namespace
}  // namespace arctos_can
