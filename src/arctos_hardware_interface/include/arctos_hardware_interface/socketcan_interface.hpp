#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "arctos_hardware_interface/mks_can_protocol.hpp"

// Linux SocketCAN transport for sending and receiving MKS CAN frames
namespace arctos_hardware_interface {

// RAII wrapper around a Linux CAN_RAW socket (for example, can0 or vcan0)
class SocketCanInterface {
   public:
    SocketCanInterface() = default;
    ~SocketCanInterface();

    // Disable copying so only one instance owns the underlying socket descriptor
    SocketCanInterface(const SocketCanInterface&) = delete;
    SocketCanInterface& operator=(const SocketCanInterface&) = delete;

    // Open and bind a CAN_RAW socket to the given Linux network interface
    // Parameters: interface_name is the SocketCAN device name (for example, "can0" or "vcan0")
    // Returns: true on success; on failure, call last_error() for details
    bool open(const std::string& interface_name);

    // Close the socket if it is currently open
    void close();

    // Check whether the socket is currently open
    // Returns: true if bound and ready for I/O
    bool is_open() const;

    // Transmit one standard 11-bit MKS CAN frame
    // Parameters: frame is the encoded MKS frame to send
    // Returns: true if the full frame was written to the socket
    bool send(const MksCanFrame& frame);

    // Wait up to timeout_ms for one standard 11-bit CAN frame
    // Parameters: timeout_ms is the poll timeout in milliseconds (0 returns immediately)
    // Returns: received frame, or std::nullopt on timeout, error, or non-standard frame
    std::optional<MksCanFrame> receive(int timeout_ms);

    // Send a request frame and wait for the matching MKS reply from the same motor ID
    // Parameters: request is the frame to send; expected_cmd is the expected reply command byte
    // (usually request.data[0]); timeout_ms is the total wait budget in milliseconds
    // Returns: validated reply frame, or std::nullopt on send failure or timeout
    std::optional<MksCanFrame> transact(const MksCanFrame& request, uint8_t expected_cmd,
                                        int timeout_ms);

    // Return the most recent error message produced by open(), send(), or receive()
    const std::string& last_error() const;

   private:
    int socket_fd_{-1};       // Linux socket file descriptor (-1 when closed)
    std::string last_error_;  // Last human-readable error message
};

}  // namespace arctos_hardware_interface
