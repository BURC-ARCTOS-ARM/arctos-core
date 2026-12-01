#include "arctos_hardware_interface/mks_client.hpp"

#include <climits>
#include <stdexcept>
#include <utility>

#include "arctos_hardware_interface/mks_can_protocol.hpp"

namespace arctos_hardware_interface {

MksClient::MksClient(arctos_can::CanTransport& transport, Now now)
    : transport_(transport), now_(std::move(now)) {}

std::optional<arctos_can::CanFrame> MksClient::transact(const arctos_can::CanFrame& request,
                                                        std::chrono::milliseconds timeout) {
    if (timeout.count() <= 0 || timeout.count() > INT_MAX) {
        throw std::invalid_argument("MKS transaction requires a positive bounded timeout");
    }
    if (request.arbitration_id == 0 || !verify_checksum(request)) {
        throw std::invalid_argument("MKS transaction requires a valid unicast request");
    }
    const auto deadline = now_() + timeout;
    transport_.send(request);
    while (now_() < deadline) {
        // Both adapters accept milliseconds. Round away from zero and check the absolute
        // deadline again after receive so a reply during the rounded interval is not accepted.
        const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - now_());
        if (remaining.count() <= 0) {
            break;
        }
        auto reply = transport_.receive(remaining);
        if (!reply || now_() >= deadline) {
            break;
        }
        if (matches_mks_reply(*reply, request.arbitration_id, request.data[0])) {
            return reply;
        }
    }
    return std::nullopt;
}

}  // namespace arctos_hardware_interface
