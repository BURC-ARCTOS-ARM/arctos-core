#include "robot_cpp/composition.hpp"

#include <iostream>
#include <memory>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <utility>

#include "robot_cpp/nodes/heartbeat_monitor.hpp"
#include "robot_cpp/services/heartbeat_monitor.hpp"

namespace robot_cpp {

Application compose(ExecutionMode mode) {
    std::cout << "[INFO] Execution mode: " << (mode == ExecutionMode::SIM ? "sim" : "hardware")
              << '\n';
    // Application services
    auto monitor = std::make_unique<services::HeartbeatMonitor>();

    // ROS infrastructure
    auto node = std::make_shared<nodes::HeartbeatMonitorNode>(std::move(monitor));

    auto executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();

    // Application assembly
    return Application({node}, std::move(executor));
}

}  // namespace robot_cpp
