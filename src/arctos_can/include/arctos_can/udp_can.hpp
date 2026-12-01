#pragma once

#include <string>

#include "arctos_can/can_transport.hpp"

namespace arctos_can {

struct Ipv4Endpoint {
    std::string host{"127.0.0.1"};
    std::uint16_t port{};
};

// Owns one registered endpoint. Use each instance from one thread at a time.
class UdpCanTransport final : public CanTransport {
   public:
    explicit UdpCanTransport(
        const Ipv4Endpoint& broker, const Ipv4Endpoint& local = {},
        std::chrono::milliseconds registration_timeout = std::chrono::milliseconds{250},
        unsigned int registration_attempts = 3);
    ~UdpCanTransport() override;

    UdpCanTransport(const UdpCanTransport&) = delete;
    UdpCanTransport& operator=(const UdpCanTransport&) = delete;
    UdpCanTransport(UdpCanTransport&&) = delete;
    UdpCanTransport& operator=(UdpCanTransport&&) = delete;

    void send(const CanFrame& frame) override;
    std::optional<CanFrame> receive(std::chrono::milliseconds timeout = {}) override;
    void close() noexcept override;

   private:
    int socket_fd_{-1};
};

}  // namespace arctos_can
