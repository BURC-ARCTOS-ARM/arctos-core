#pragma once

#include "arctos_cpp/application.hpp"
#include "arctos_cpp/execution_mode.hpp"

namespace arctos_cpp {

// Construct and assemble the application's dependencies.
[[nodiscard]] Application compose(ExecutionMode mode);

}  // namespace arctos_cpp
