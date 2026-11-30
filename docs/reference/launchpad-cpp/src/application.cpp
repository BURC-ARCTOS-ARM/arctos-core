#include "arctos_cpp/application.hpp"

#include <stdexcept>
#include <utility>

namespace arctos_cpp {

Application::Application(std::vector<rclcpp::Node::SharedPtr> nodes,
                         std::unique_ptr<rclcpp::Executor> executor)
    : nodes_(std::move(nodes)), executor_(std::move(executor)) {
    if (!executor_) {
        throw std::invalid_argument("Executor is required");
    }
}

void Application::run() {
    for (const auto& node : nodes_) {
        executor_->add_node(node);
    }

    executor_->spin();
}

}  // namespace arctos_cpp
