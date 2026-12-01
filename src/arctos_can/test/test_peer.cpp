#include <charconv>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "arctos_can/udp_can.hpp"
#include "arctos_can/wire.hpp"

namespace {
using namespace arctos_can;

CanFrame parse_frame(const std::string& hex) {
    WireFrame wire{};
    if (hex.size() != 2 * wire.size()) {
        throw std::invalid_argument("Expected a hex wire frame");
    }
    for (std::size_t index = 0; index < wire.size(); ++index) {
        const char* begin = hex.data() + 2 * index;
        const auto [end, error] = std::from_chars(begin, begin + 2, wire[index], 16);
        if (end != begin + 2 || error != std::errc{}) {
            throw std::invalid_argument("Invalid hex");
        }
    }
    return decode_frame(wire).value();
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        return 2;
    }
    try {
        const auto port = std::stoi(argv[1]);
        if (port < 1 || port > 65535) {
            throw std::invalid_argument("Invalid broker port");
        }
        arctos_can::UdpCanTransport participant({.port = static_cast<std::uint16_t>(port)});
        std::cout << "READY" << std::endl;
        std::string command;
        while (std::getline(std::cin, command)) {
            if (command.starts_with("send ")) {
                participant.send(parse_frame(command.substr(5)));
                std::cout << "OK" << std::endl;
            } else if (command == "receive") {
                if (const auto frame = participant.receive(std::chrono::seconds{2})) {
                    for (const auto byte : arctos_can::encode_frame(*frame)) {
                        std::cout << std::hex << std::setw(2) << std::setfill('0')
                                  << static_cast<unsigned int>(byte);
                    }
                    std::cout << std::endl;
                } else {
                    std::cout << "NONE" << std::endl;
                }
            } else if (command == "close") {
                participant.close();
                std::cout << "CLOSED" << std::endl;
                return 0;
            } else {
                throw std::invalid_argument("Unknown peer command");
            }
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
