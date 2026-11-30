#!/usr/bin/env bash

# ============================================================
# TITLE: BURC Launchpad Workspace Build
# DESCRIPTION: Compile the project ROS 2 workspace
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
# ============================================================

set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

ORANGE=$'\033[38;5;208m'
BOLD=$'\033[1m'
RESET=$'\033[0m'

printf '\n%b%s Build%b\n' "${BOLD}${ORANGE}" '🦾 ARCTOS' "${RESET}"

printf '%b======================%b\n\n' \
    "${ORANGE}" "${RESET}"

/opt/venv/bin/python "$(command -v colcon)" build \
    --base-paths src \
    --merge-install \
    --event-handlers console_direct+ \
    --cmake-args \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        -DPython3_EXECUTABLE=/opt/venv/bin/python \
        -DBUILD_TESTING=ON

printf '\n%bBuild complete.%b\n' "${BOLD}${ORANGE}" "${RESET}"
