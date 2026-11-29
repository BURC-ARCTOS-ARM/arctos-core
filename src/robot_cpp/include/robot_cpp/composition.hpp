#pragma once

#include "robot_cpp/application.hpp"
#include "robot_cpp/execution_mode.hpp"

namespace robot_cpp {

// Construct and assemble the application's dependencies.
[[nodiscard]] Application compose(ExecutionMode mode);

}  // namespace robot_cpp
