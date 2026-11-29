#include "arctos_cpp/nodes/heartbeat_monitor.hpp"

#include <stdexcept>
#include <utility>

namespace arctos_cpp::nodes {

HeartbeatMonitorNode::HeartbeatMonitorNode(std::unique_ptr<services::HeartbeatMonitor> monitor)
    : Node("heartbeat_monitor"), monitor_(std::move(monitor)) {
    if (!monitor_) {
        throw std::invalid_argument("Heartbeat monitor is required");
    }

    subscription_ = create_subscription<std_msgs::msg::UInt64>(
        "heartbeat", 10, [this](const std_msgs::msg::UInt64& message) { on_heartbeat(message); });
}

void HeartbeatMonitorNode::on_heartbeat(const std_msgs::msg::UInt64& message) {
    const bool continuous = monitor_->observe(message.data);

    if (continuous) {
        RCLCPP_INFO_STREAM(get_logger(), "Received heartbeat " << message.data);
    } else {
        RCLCPP_WARN_STREAM(get_logger(), "Heartbeat discontinuity: " << message.data);
    }
}

}  // namespace arctos_cpp::nodes
