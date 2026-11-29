#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int64.hpp>

#include "arctos_cpp/services/heartbeat_monitor.hpp"

namespace arctos_cpp::nodes {

// ROS adapter responsible for receiving heartbeat messages.
//
// Heartbeat monitoring logic is supplied through
// constructor-based dependency injection.
class HeartbeatMonitorNode final : public rclcpp::Node {
   public:
    explicit HeartbeatMonitorNode(std::unique_ptr<services::HeartbeatMonitor> monitor);

   private:
    void on_heartbeat(const std_msgs::msg::UInt64& message);

    std::unique_ptr<services::HeartbeatMonitor> monitor_;

    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr subscription_;
};

}  // namespace arctos_cpp::nodes
