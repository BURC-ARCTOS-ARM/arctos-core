#include "arctos_cpp/services/heartbeat_monitor.hpp"

namespace arctos_cpp::services {

bool HeartbeatMonitor::observe(std::uint64_t sequence) {
    const bool continuous =
        !previous_sequence_.has_value() || sequence == previous_sequence_.value() + 1;

    previous_sequence_ = sequence;
    ++received_count_;

    return continuous;
}

std::uint64_t HeartbeatMonitor::received_count() const noexcept {
    return received_count_;
}

}  // namespace arctos_cpp::services
