#include "transport_configuration.hpp"

#include <arpa/inet.h>
#include <net/if.h>

#include <charconv>
#include <stdexcept>

#include "arctos_can/socketcan_transport.hpp"

namespace arctos_hardware_interface {

TransportConfiguration parse_transport_configuration(
    const std::unordered_map<std::string, std::string>& parameters) {
    const auto get = [&parameters](const char* key) {
        const auto it = parameters.find(key);
        return it == parameters.end() ? std::string{} : it->second;
    };
    const auto type = get("can_transport");
    const auto interface = get("can_interface");
    const auto host = get("can_broker_host");
    const auto port = get("can_broker_port");

    if (type == "socketcan") {
        if (interface.empty() || interface.size() >= IF_NAMESIZE ||
            interface.find_first_of(" /:\t\r\n") != std::string::npos ||
            interface.find('\0') != std::string::npos || interface == "." || interface == "..") {
            throw std::invalid_argument("SocketCAN requires an explicit, valid can_interface");
        }
        if (!host.empty() || !port.empty()) {
            throw std::invalid_argument("SocketCAN cannot use UDP broker parameters");
        }
        return {interface};
    }
    if (type == "udp") {
        if (!interface.empty()) {
            throw std::invalid_argument("UDP CAN cannot use can_interface");
        }
        in_addr address{};
        if (host.find('\0') != std::string::npos ||
            inet_pton(AF_INET, host.c_str(), &address) != 1 ||
            address.s_addr == htonl(INADDR_ANY) || address.s_addr == htonl(INADDR_BROADCAST) ||
            IN_MULTICAST(ntohl(address.s_addr))) {
            throw std::invalid_argument("UDP CAN requires a numeric unicast can_broker_host");
        }
        uint16_t port_number = 0;
        const auto end = port.data() + port.size();
        const auto result = std::from_chars(port.data(), end, port_number);
        if (result.ec != std::errc{} || result.ptr != end || port_number == 0) {
            throw std::invalid_argument("UDP CAN requires can_broker_port in 1..65535");
        }
        return {arctos_can::Ipv4Endpoint{.host = host, .port = port_number}};
    }
    throw std::invalid_argument("can_transport must explicitly select socketcan or udp");
}

std::unique_ptr<arctos_can::CanTransport> open_transport(const TransportConfiguration& config) {
    if (const auto* interface = std::get_if<std::string>(&config.endpoint)) {
        return std::make_unique<arctos_can::SocketCanTransport>(*interface);
    }
    const auto& broker = std::get<arctos_can::Ipv4Endpoint>(config.endpoint);
    // Let the OS choose a local address and ephemeral port for the configured broker.
    return std::make_unique<arctos_can::UdpCanTransport>(broker,
                                                         arctos_can::Ipv4Endpoint{"0.0.0.0", 0});
}

}  // namespace arctos_hardware_interface
