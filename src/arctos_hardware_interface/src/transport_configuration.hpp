#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <variant>

#include "arctos_can/udp_can.hpp"

namespace arctos_hardware_interface {

// A SocketCAN interface name or an IPv4 UDP broker endpoint.
struct TransportConfiguration {
    std::variant<std::string, arctos_can::Ipv4Endpoint> endpoint;
};

TransportConfiguration parse_transport_configuration(
    const std::unordered_map<std::string, std::string>& parameters);
std::unique_ptr<arctos_can::CanTransport> open_transport(const TransportConfiguration& config);

}  // namespace arctos_hardware_interface
