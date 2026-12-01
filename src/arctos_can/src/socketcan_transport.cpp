// SPDX-License-Identifier: MIT
// Based on Garrett Sylvia's original SocketCAN implementation (MIT).
#include "arctos_can/socketcan_transport.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <climits>
#include <stdexcept>
#include <system_error>

namespace arctos_can {

SocketCanTransport::SocketCanTransport(const std::string& interface_name) {
    if (interface_name.empty() || interface_name.size() >= IF_NAMESIZE ||
        interface_name.find('\0') != std::string::npos) {
        throw std::invalid_argument("Invalid SocketCAN interface name");
    }
    const auto index = ::if_nametoindex(interface_name.c_str());
    if (index == 0) {
        throw std::system_error(errno, std::generic_category(),
                                "SocketCAN interface " + interface_name);
    }

    socket_fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW);
    if (socket_fd_ < 0) {
        throw std::system_error(errno, std::generic_category(), "SocketCAN socket");
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    if (::bind(socket_fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
        const int error = errno;
        close();
        throw std::system_error(error, std::generic_category(), "SocketCAN bind " + interface_name);
    }
}

SocketCanTransport::~SocketCanTransport() {
    close();
}

void SocketCanTransport::close() noexcept {
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

void SocketCanTransport::send(const CanFrame& frame) {
    if (socket_fd_ < 0) {
        throw std::logic_error("SocketCAN transport is closed");
    }
    if (!is_valid_frame(frame)) {
        throw std::invalid_argument("Invalid Classical CAN frame");
    }
    can_frame raw{};
    raw.can_id = frame.arbitration_id | (frame.is_extended_id ? CAN_EFF_FLAG : 0);
    raw.len = frame.dlc;
    std::copy_n(frame.data.begin(), frame.dlc, raw.data);
    const auto written = ::write(socket_fd_, &raw, sizeof(raw));
    if (written != static_cast<ssize_t>(sizeof(raw))) {
        throw std::system_error(written < 0 ? errno : EIO, std::generic_category(),
                                "SocketCAN write");
    }
}

std::optional<CanFrame> SocketCanTransport::receive(std::chrono::milliseconds timeout) {
    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::milliseconds;
    if (socket_fd_ < 0) {
        throw std::logic_error("SocketCAN transport is closed");
    }
    if (timeout.count() < 0 || timeout.count() > INT_MAX) {
        throw std::invalid_argument("SocketCAN timeout outside supported poll range");
    }

    const auto deadline = Clock::now() + timeout;
    for (unsigned int attempts = 0; timeout.count() == 0 ? attempts < 64 : Clock::now() < deadline;
         ++attempts) {
        const auto remaining = std::chrono::ceil<Milliseconds>(deadline - Clock::now()).count();
        pollfd socket{.fd = socket_fd_, .events = POLLIN, .revents = 0};
        const auto ready = ::poll(&socket, 1, remaining > 0 ? static_cast<int>(remaining) : 0);
        if (ready == 0) {
            break;
        }
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::system_error(errno, std::generic_category(), "SocketCAN poll");
        }
        if ((socket.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            throw std::system_error((socket.revents & POLLNVAL) != 0 ? EBADF : EIO,
                                    std::generic_category(),
                                    "SocketCAN poll reported a socket failure");
        }

        can_frame raw{};
        const auto received = ::read(socket_fd_, &raw, sizeof(raw));
        if (received < 0) {
            if (errno == EAGAIN || errno == EINTR) {
                continue;
            }
            throw std::system_error(errno, std::generic_category(), "SocketCAN read");
        }
        if (received != static_cast<ssize_t>(sizeof(raw)) ||
            (raw.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0) {
            continue;
        }
        CanFrame frame{.arbitration_id = raw.can_id & CAN_EFF_MASK,
                       .dlc = raw.len,
                       .is_extended_id = (raw.can_id & CAN_EFF_FLAG) != 0};
        if (!is_valid_frame(frame)) {
            continue;
        }
        if (timeout.count() != 0 && Clock::now() >= deadline) {
            break;
        }
        std::copy_n(raw.data, frame.dlc, frame.data.begin());
        return frame;
    }
    return std::nullopt;
}

}  // namespace arctos_can
