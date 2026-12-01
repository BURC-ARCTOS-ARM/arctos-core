#include "arctos_can/udp_can.hpp"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <climits>
#include <stdexcept>
#include <system_error>

#include "arctos_can/wire.hpp"

namespace arctos_can {
namespace {
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::milliseconds;
using Datagram = std::array<std::uint8_t, WireFrame{}.size() + 1>;

sockaddr_in socket_address(const Ipv4Endpoint& endpoint) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(endpoint.port);
    if (inet_pton(AF_INET, endpoint.host.c_str(), &address.sin_addr) != 1) {
        throw std::invalid_argument("Expected a numeric IPv4 address");
    }
    return address;
}

void check_timeout(Milliseconds timeout) {
    if (timeout.count() < 0 || timeout.count() > INT_MAX) {
        throw std::invalid_argument("UDP timeout outside supported poll range");
    }
}

void send_datagram(int fd, std::span<const std::uint8_t> data) {
    if (::send(fd, data.data(), data.size(), MSG_DONTWAIT) < 0) {
        throw std::system_error(errno, std::generic_category(), "UDP CAN send");
    }
}

std::optional<std::span<const std::uint8_t>> receive_datagram(int fd, Datagram& buffer,
                                                              Clock::time_point deadline) {
    for (;;) {
        const auto remaining = std::chrono::ceil<Milliseconds>(deadline - Clock::now()).count();
        pollfd socket{.fd = fd, .events = POLLIN, .revents = 0};
        const auto ready = ::poll(&socket, 1, remaining > 0 ? static_cast<int>(remaining) : 0);
        if (ready == 0) {
            return std::nullopt;
        }
        if (ready < 0) {
            if (errno == EINTR && Clock::now() < deadline) {
                continue;
            }
            if (errno == EINTR) {
                return std::nullopt;
            }
            throw std::system_error(errno, std::generic_category(), "UDP CAN poll");
        }
        // The extra buffer byte detects oversized datagrams even when recv truncates them.
        const auto size = ::recv(fd, buffer.data(), buffer.size(), MSG_DONTWAIT);
        if (size >= 0) {
            return std::span(buffer).first(static_cast<std::size_t>(size));
        }
        if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            throw std::system_error(errno, std::generic_category(), "UDP CAN receive");
        }
        if (Clock::now() >= deadline) {
            return std::nullopt;
        }
    }
}

bool register_endpoint(int fd, Milliseconds timeout, unsigned int attempts) {
    const auto request = static_cast<std::uint8_t>(MessageType::Register);
    Datagram buffer{};
    for (unsigned int attempt = 0; attempt < attempts; ++attempt) {
        const auto deadline = Clock::now() + timeout;
        try {
            send_datagram(fd, std::span(&request, 1));
            while (Clock::now() < deadline) {
                const auto response = receive_datagram(fd, buffer, deadline);
                if (!response || Clock::now() >= deadline) {
                    break;
                }
                if (response->size() == 1 &&
                    response->front() == static_cast<std::uint8_t>(MessageType::RegisterAck)) {
                    return true;
                }
            }
        } catch (const std::system_error& error) {
            if (error.code().value() != ECONNREFUSED) {
                throw;
            }
        }
    }
    return false;
}
}  // namespace

UdpCanTransport::UdpCanTransport(const Ipv4Endpoint& broker, const Ipv4Endpoint& local,
                                 Milliseconds registration_timeout,
                                 unsigned int registration_attempts) {
    check_timeout(registration_timeout);
    if (broker.port == 0 || registration_timeout.count() == 0 || registration_attempts == 0) {
        throw std::invalid_argument("Registration requires a broker port, timeout and attempts");
    }

    const auto remote_address = socket_address(broker);
    const auto local_address = socket_address(local);
    socket_fd_ = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (socket_fd_ < 0) {
        throw std::system_error(errno, std::generic_category(), "UDP CAN socket");
    }
    try {
        if (::bind(socket_fd_, reinterpret_cast<const sockaddr*>(&local_address),
                   sizeof(local_address)) < 0) {
            throw std::system_error(errno, std::generic_category(), "UDP CAN bind");
        }
        if (::connect(socket_fd_, reinterpret_cast<const sockaddr*>(&remote_address),
                      sizeof(remote_address)) < 0) {
            throw std::system_error(errno, std::generic_category(), "UDP CAN connect");
        }
        if (!register_endpoint(socket_fd_, registration_timeout, registration_attempts)) {
            throw std::system_error(ETIMEDOUT, std::generic_category(),
                                    "Virtual CAN broker did not acknowledge registration");
        }
    } catch (...) {
        close();
        throw;
    }
}

UdpCanTransport::~UdpCanTransport() {
    close();
}

void UdpCanTransport::send(const CanFrame& frame) {
    if (socket_fd_ < 0) {
        throw std::logic_error("UDP CAN transport is closed");
    }
    send_datagram(socket_fd_, encode_frame(frame));
}

std::optional<CanFrame> UdpCanTransport::receive(Milliseconds timeout) {
    if (socket_fd_ < 0) {
        throw std::logic_error("UDP CAN transport is closed");
    }
    check_timeout(timeout);
    const auto deadline = Clock::now() + timeout;
    Datagram buffer{};
    for (unsigned int attempts = 0; timeout.count() == 0 ? attempts < 64 : Clock::now() < deadline;
         ++attempts) {
        const auto datagram = receive_datagram(socket_fd_, buffer, deadline);
        if (!datagram || (timeout.count() != 0 && Clock::now() >= deadline)) {
            break;
        }
        if (auto frame = decode_frame(*datagram)) {
            return frame;
        }
    }
    return std::nullopt;
}

void UdpCanTransport::close() noexcept {
    if (socket_fd_ >= 0) {
        const auto request = static_cast<std::uint8_t>(MessageType::Unregister);
        (void)::send(socket_fd_, &request, 1, MSG_DONTWAIT);
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

}  // namespace arctos_can
