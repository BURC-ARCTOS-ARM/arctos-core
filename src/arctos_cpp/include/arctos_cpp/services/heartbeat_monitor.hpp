#pragma once

#include <cstdint>
#include <optional>

namespace arctos_cpp::services {

// Pure application logic. No dependency on ROS 2.
//
// Detects discontinuities in the received heartbeat sequence.
class HeartbeatMonitor {
   public:
    HeartbeatMonitor() = default;

    [[nodiscard]] bool observe(std::uint64_t sequence);
    [[nodiscard]] std::uint64_t received_count() const noexcept;

   private:
    std::optional<std::uint64_t> previous_sequence_;
    std::uint64_t received_count_{0};
};

}  // namespace arctos_cpp::services
