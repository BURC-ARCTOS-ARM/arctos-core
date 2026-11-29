#pragma once

#include <stdexcept>
#include <string_view>

namespace arctos_cpp {

// Determines which external dependency implementations
// are instantiated by the composition root.
enum class ExecutionMode {
    SIM,
    HARDWARE,
};

[[nodiscard]] inline ExecutionMode parse_execution_mode(std::string_view value) {
    if (value == "sim") {
        return ExecutionMode::SIM;
    }

    if (value == "hardware") {
        return ExecutionMode::HARDWARE;
    }

    throw std::invalid_argument("Invalid execution mode. Expected 'sim' or 'hardware'.");
}

}  // namespace arctos_cpp
