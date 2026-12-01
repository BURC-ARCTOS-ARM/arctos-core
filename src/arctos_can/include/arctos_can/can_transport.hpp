#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>

namespace arctos_can {

// Device-neutral Classical CAN data frame. Only the first dlc bytes are significant.
struct CanFrame {
    std::uint32_t arbitration_id{};
    std::uint8_t dlc{};
    std::array<std::uint8_t, 8> data{};
    bool is_extended_id{};
};

class CanTransport {
   public:
    virtual ~CanTransport() = default;
    virtual void send(const CanFrame& frame) = 0;
    virtual std::optional<CanFrame> receive(std::chrono::milliseconds timeout = {}) = 0;
    virtual void close() noexcept = 0;
};

}  // namespace arctos_can
