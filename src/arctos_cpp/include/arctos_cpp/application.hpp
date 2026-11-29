#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace arctos_cpp {

// Top-level owner of the application's runtime components.
class Application {
   public:
    Application(std::vector<rclcpp::Node::SharedPtr> nodes,
                std::unique_ptr<rclcpp::Executor> executor);

    void run();

   private:
    std::vector<rclcpp::Node::SharedPtr> nodes_;
    std::unique_ptr<rclcpp::Executor> executor_;
};

}  // namespace arctos_cpp
