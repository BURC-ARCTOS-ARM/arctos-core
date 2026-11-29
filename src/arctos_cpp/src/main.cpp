#include <cstdlib>
#include <exception>
#include <iostream>
#include <rclcpp/rclcpp.hpp>

#include "arctos_cpp/composition.hpp"
#include "arctos_cpp/execution_mode.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    int exit_code = 0;

    try {
        const char* mode_env = std::getenv("LAUNCHPAD_MODE");

        const auto mode = arctos_cpp::parse_execution_mode(mode_env != nullptr ? mode_env : "sim");

        auto application = arctos_cpp::compose(mode);
        application.run();
    } catch (const std::exception& error) {
        std::cerr << "Application failure: " << error.what() << '\n';

        exit_code = 1;
    }

    rclcpp::shutdown();

    return exit_code;
}
