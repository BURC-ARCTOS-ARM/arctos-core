#pragma once

#include <functional>

#include "arctos_can/can_transport.hpp"

namespace arctos_hardware_interface {

class MksClient {
   public:
    using Clock = std::chrono::steady_clock;
    using Now = std::function<Clock::time_point()>;
    explicit MksClient(arctos_can::CanTransport& transport, Now now = Clock::now);

    // Empty means deadline elapsed without a match. Transport exceptions propagate.
    std::optional<arctos_can::CanFrame> transact(const arctos_can::CanFrame& request,
                                                 std::chrono::milliseconds timeout);

   private:
    arctos_can::CanTransport& transport_;
    Now now_;
};

}  // namespace arctos_hardware_interface
