// SPDX-License-Identifier: MIT
#pragma once

#include <string>

#include "arctos_can/can_transport.hpp"

namespace arctos_can {

// Linux Classical SocketCAN adapter, based on Garrett Sylvia's original implementation (MIT).
class SocketCanTransport final : public CanTransport {
   public:
    explicit SocketCanTransport(const std::string& interface_name);
    ~SocketCanTransport() override;
    SocketCanTransport(const SocketCanTransport&) = delete;
    SocketCanTransport& operator=(const SocketCanTransport&) = delete;

    void send(const CanFrame& frame) override;
    std::optional<CanFrame> receive(std::chrono::milliseconds timeout = {}) override;
    void close() noexcept override;

   private:
    int socket_fd_{-1};
};

}  // namespace arctos_can
