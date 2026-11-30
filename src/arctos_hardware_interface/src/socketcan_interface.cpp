#include "arctos_hardware_interface/socketcan_interface.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace arctos_hardware_interface {

SocketCanInterface::~SocketCanInterface() {
    close();
}

bool SocketCanInterface::open(const std::string& interface_name) {
    // Close any previous descriptor before reopening
    close();
    last_error_.clear();

    // Open a raw SocketCAN descriptor
    const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        last_error_ = std::string("socket(PF_CAN) failed: ") + std::strerror(errno);
        return false;
    }

    // Look up the Linux network interface index for the requested CAN device
    struct ifreq ifr{};
    std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        last_error_ =
            "ioctl(SIOCGIFINDEX) failed for '" + interface_name + "': " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    // Bind the socket to the resolved CAN interface
    struct sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        last_error_ = "bind() failed for '" + interface_name + "': " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    socket_fd_ = fd;
    return true;
}

void SocketCanInterface::close() {
    if (socket_fd_ >= 0) {
        ::close(socket_fd_);
        socket_fd_ = -1;
    }
}

bool SocketCanInterface::is_open() const {
    return socket_fd_ >= 0;
}

bool SocketCanInterface::send(const MksCanFrame& frame) {
    if (socket_fd_ < 0) {
        last_error_ = "CAN socket is not open";
        return false;
    }
    if (frame.dlc > 8) {
        last_error_ = "CAN frame DLC exceeds 8 bytes";
        return false;
    }

    // Pack into a standard 11-bit Linux can_frame
    struct can_frame raw{};
    raw.can_id = frame.can_id & CAN_SFF_MASK;
    raw.can_dlc = frame.dlc;
    std::memcpy(raw.data, frame.data.data(), frame.dlc);

    const ssize_t written = ::write(socket_fd_, &raw, sizeof(raw));
    if (written != static_cast<ssize_t>(sizeof(raw))) {
        last_error_ = std::string("write() failed: ") + std::strerror(errno);
        return false;
    }
    return true;
}

std::optional<MksCanFrame> SocketCanInterface::receive(int timeout_ms) {
    if (socket_fd_ < 0) {
        last_error_ = "CAN socket is not open";
        return std::nullopt;
    }

    // Wait for incoming data without blocking past timeout_ms
    struct pollfd pfd{};
    pfd.fd = socket_fd_;
    pfd.events = POLLIN;
    const int ready = ::poll(&pfd, 1, timeout_ms);
    if (ready <= 0) {
        if (ready < 0) {
            last_error_ = std::string("poll() failed: ") + std::strerror(errno);
        }
        return std::nullopt;
    }

    struct can_frame raw{};
    const ssize_t bytes_read = ::read(socket_fd_, &raw, sizeof(raw));
    if (bytes_read != static_cast<ssize_t>(sizeof(raw))) {
        last_error_ = std::string("read() failed: ") + std::strerror(errno);
        return std::nullopt;
    }

    // Ignore extended, remote-transmission, and bus-error frames (MKS uses standard 11-bit data
    // frames)
    if ((raw.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0) {
        return std::nullopt;
    }

    MksCanFrame frame{};
    frame.can_id = static_cast<uint16_t>(raw.can_id & CAN_SFF_MASK);
    frame.dlc = raw.can_dlc;
    std::memcpy(frame.data.data(), raw.data, frame.dlc);
    return frame;
}

std::optional<MksCanFrame> SocketCanInterface::transact(const MksCanFrame& request,
                                                        uint8_t expected_cmd, int timeout_ms) {
    if (!send(request)) {
        return std::nullopt;
    }

    // Loop until the matching reply arrives or the total timeout expires
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

    while (true) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return std::nullopt;
        }

        const int remaining_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        auto reply = receive(remaining_ms > 0 ? remaining_ms : 1);
        if (!reply.has_value()) {
            return std::nullopt;
        }

        // Accept only a checksum-valid reply from the same driver ID and command code
        if (reply->can_id == request.can_id && reply->dlc >= 2 && reply->data[0] == expected_cmd &&
            verify_checksum(*reply)) {
            return reply;
        }
    }
}

const std::string& SocketCanInterface::last_error() const {
    return last_error_;
}

}  // namespace arctos_hardware_interface
