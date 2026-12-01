#pragma once

#include <span>

#include "arctos_can/can_transport.hpp"

namespace arctos_can {

enum class MessageType : std::uint8_t { Register = 1, Unregister, Frame, RegisterAck };
using WireFrame = std::array<std::uint8_t, 14>;

// Throws std::invalid_argument for an invalid data frame.
WireFrame encode_frame(const CanFrame& frame);
std::optional<CanFrame> decode_frame(std::span<const std::uint8_t> datagram);

}  // namespace arctos_can
