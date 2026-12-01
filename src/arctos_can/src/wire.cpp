#include "arctos_can/wire.hpp"

#include <algorithm>
#include <stdexcept>

namespace arctos_can {
namespace {
constexpr std::uint32_t kExtendedFlag = 0x80000000;
constexpr std::uint32_t kReservedFlags = 0x60000000;
constexpr std::uint32_t kExtendedMask = 0x1fffffff;
constexpr std::uint32_t kStandardMask = 0x7ff;

bool valid(const CanFrame& frame) {
    return frame.dlc <= frame.data.size() &&
           frame.arbitration_id <= (frame.is_extended_id ? kExtendedMask : kStandardMask);
}
}  // namespace

WireFrame encode_frame(const CanFrame& frame) {
    if (!valid(frame)) {
        throw std::invalid_argument("Invalid Classical CAN data frame");
    }
    const auto identifier = frame.arbitration_id | (frame.is_extended_id ? kExtendedFlag : 0);
    WireFrame datagram{
        static_cast<std::uint8_t>(MessageType::Frame), static_cast<std::uint8_t>(identifier >> 24),
        static_cast<std::uint8_t>(identifier >> 16),   static_cast<std::uint8_t>(identifier >> 8),
        static_cast<std::uint8_t>(identifier),         frame.dlc};
    std::copy_n(frame.data.begin(), frame.dlc, datagram.begin() + 6);
    return datagram;
}

std::optional<CanFrame> decode_frame(std::span<const std::uint8_t> datagram) {
    if (datagram.size() != WireFrame{}.size() ||
        datagram[0] != static_cast<std::uint8_t>(MessageType::Frame)) {
        return std::nullopt;
    }
    std::uint32_t identifier = 0;
    for (const auto byte : datagram.subspan(1, 4)) {
        identifier = (identifier << 8) | byte;
    }
    CanFrame frame{.arbitration_id = identifier & kExtendedMask,
                   .dlc = datagram[5],
                   .is_extended_id = (identifier & kExtendedFlag) != 0};
    if ((identifier & kReservedFlags) != 0 || !valid(frame)) {
        return std::nullopt;
    }
    std::copy_n(datagram.begin() + 6, frame.dlc, frame.data.begin());
    return frame;
}

}  // namespace arctos_can
