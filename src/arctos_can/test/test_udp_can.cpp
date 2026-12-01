#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <future>
#include <stdexcept>
#include <system_error>
#include <thread>

#include "arctos_can/socketcan_transport.hpp"
#include "arctos_can/udp_can.hpp"
#include "arctos_can/wire.hpp"

namespace arctos_can {
namespace {
using namespace std::chrono_literals;

class UdpTransportTest : public testing::Test {
   protected:
    void SetUp() override {
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        ASSERT_GE(fd_, 0);
        const timeval timeout{.tv_sec = 2, .tv_usec = 0};
        ASSERT_EQ(::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)), 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ASSERT_EQ(::bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
        socklen_t size = sizeof(address);
        ASSERT_EQ(::getsockname(fd_, reinterpret_cast<sockaddr*>(&address), &size), 0);
        broker_.port = ntohs(address.sin_port);
    }

    void TearDown() override {
        if (fd_ >= 0) {
            ::close(fd_);
        }
    }

    int fd_{-1};
    Ipv4Endpoint broker_;
};

TEST_F(UdpTransportTest, RetriesRegistersExchangesFramesAndDeregisters) {
    const CanFrame outgoing{
        .arbitration_id = 0x1abcdef, .dlc = 1, .data = {0x42}, .is_extended_id = true};
    const CanFrame incoming{.arbitration_id = 0x7ff, .dlc = 0};
    std::jthread broker([&] {
        sockaddr_in peer{};
        socklen_t size = sizeof(peer);
        std::array<std::uint8_t, 15> buffer{};
        const auto read = [&] {
            return ::recvfrom(fd_, buffer.data(), buffer.size(), 0,
                              reinterpret_cast<sockaddr*>(&peer), &size);
        };
        const auto send = [&](std::span<const std::uint8_t> bytes) {
            return ::sendto(fd_, bytes.data(), bytes.size(), 0,
                            reinterpret_cast<const sockaddr*>(&peer), size);
        };
        ASSERT_EQ(read(), 1);
        ASSERT_EQ(buffer[0], static_cast<std::uint8_t>(MessageType::Register));
        const std::array<std::uint8_t, 2> bad{4, 0};
        ASSERT_EQ(send(bad), 2);
        ASSERT_EQ(read(), 1);
        ASSERT_EQ(buffer[0], static_cast<std::uint8_t>(MessageType::Register));
        const std::array<std::uint8_t, 1> ack{4};
        ASSERT_EQ(send(ack), 1);
        ASSERT_EQ(read(), 14);
        const auto decoded = decode_frame(std::span(buffer).first(14));
        ASSERT_TRUE(decoded);
        EXPECT_EQ(encode_frame(*decoded), encode_frame(outgoing));
        // Drop delayed control bytes, an oversized valid-looking prefix and frames
        // from a source other than the configured (connected) broker socket.
        ASSERT_EQ(send(ack), 1);
        ASSERT_EQ(send(bad), 2);
        const auto unrelated = encode_frame(CanFrame{.arbitration_id = 0x123});
        std::array<std::uint8_t, 64> oversized{};
        std::copy(unrelated.begin(), unrelated.end(), oversized.begin());
        ASSERT_EQ(send(oversized), 64);
        const int foreign = ::socket(AF_INET, SOCK_DGRAM, 0);
        ASSERT_GE(foreign, 0);
        const auto sent = ::sendto(foreign, unrelated.data(), unrelated.size(), 0,
                                   reinterpret_cast<const sockaddr*>(&peer), size);
        ::close(foreign);
        ASSERT_EQ(sent, 14);
        ASSERT_EQ(send(encode_frame(incoming)), 14);
        ASSERT_EQ(read(), 1);
        EXPECT_EQ(buffer[0], static_cast<std::uint8_t>(MessageType::Unregister));
    });

    UdpCanTransport transport(broker_, {}, 250ms, 3);
    EXPECT_FALSE(transport.receive());
    transport.send(outgoing);
    const auto frame = transport.receive(2s);
    ASSERT_TRUE(frame);
    EXPECT_EQ(encode_frame(*frame), encode_frame(incoming));
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(transport.receive(20ms));
    EXPECT_GE(std::chrono::steady_clock::now() - start, 20ms);
    transport.close();
    transport.close();
    EXPECT_THROW(transport.send(outgoing), std::logic_error);
    EXPECT_THROW(transport.receive(), std::logic_error);
}

TEST_F(UdpTransportTest, FailedHandshakeReleasesLocalEndpoint) {
    EXPECT_THROW(UdpCanTransport(broker_, {}, 25ms, 2), std::system_error);
    sockaddr_in peer{};
    socklen_t size = sizeof(peer);
    std::array<std::uint8_t, 15> buffer{};
    ASSERT_EQ(
        ::recvfrom(fd_, buffer.data(), buffer.size(), 0, reinterpret_cast<sockaddr*>(&peer), &size),
        1);
    ASSERT_EQ(buffer[0], static_cast<std::uint8_t>(MessageType::Register));
    const int probe = ::socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(probe, 0);
    EXPECT_EQ(::bind(probe, reinterpret_cast<const sockaddr*>(&peer), size), 0);
    ::close(probe);
}

TEST_F(UdpTransportTest, MalformedTrafficCannotExtendReceiveDeadline) {
    std::promise<void> traffic_started;
    auto ready = traffic_started.get_future();
    std::jthread broker([&](const std::stop_token& stop) {
        sockaddr_in peer{};
        socklen_t size = sizeof(peer);
        std::array<std::uint8_t, 1> registration{};
        ASSERT_EQ(::recvfrom(fd_, registration.data(), registration.size(), 0,
                             reinterpret_cast<sockaddr*>(&peer), &size),
                  1);
        const std::array<std::uint8_t, 1> ack{4};
        const std::array<std::uint8_t, 2> malformed{3, 0};
        const auto* destination = reinterpret_cast<const sockaddr*>(&peer);
        ASSERT_EQ(::sendto(fd_, ack.data(), ack.size(), 0, destination, size), 1);
        ASSERT_EQ(::sendto(fd_, malformed.data(), malformed.size(), 0, destination, size), 2);
        traffic_started.set_value();
        // A finite backstop prevents the test itself from hanging on a regression.
        const auto stop_by = std::chrono::steady_clock::now() + 2s;
        while (!stop.stop_requested() && std::chrono::steady_clock::now() < stop_by) {
            (void)::sendto(fd_, malformed.data(), malformed.size(), MSG_DONTWAIT, destination,
                           size);
        }
    });
    UdpCanTransport transport(broker_);
    ASSERT_EQ(ready.wait_for(2s), std::future_status::ready);
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(transport.receive(25ms));
    const auto elapsed = std::chrono::steady_clock::now() - start;
    broker.request_stop();
    EXPECT_GE(elapsed, 25ms);
    EXPECT_LT(elapsed, 1s);
}

TEST(SocketCanTransport, RejectsInvalidAndNonexistentInterfaceOffline) {
    EXPECT_THROW(SocketCanTransport(""), std::invalid_argument);
    // Linux interface names cannot contain spaces, so lookup fails before opening a CAN socket.
    EXPECT_THROW(SocketCanTransport("arctos missing"), std::system_error);
}

}  // namespace
}  // namespace arctos_can
