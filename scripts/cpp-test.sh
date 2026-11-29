#!/usr/bin/env bash

# ============================================================
# TITLE: BURC Launchpad C/C++ Testing
# DESCRIPTION: Execute CMake-based ROS workspace tests
# AUTHOR: Cole H. Shaigec
# DATE: Fall 2026
# MAINTAINERS: Boston University Robotics Club
# ============================================================

set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

COLCON=(/opt/venv/bin/python "$(command -v colcon)")

# Discover CMake-based packages using colcon's package
# classifications. Python packages are tested separately
# through the centralized Launchpad pytest launcher.
PACKAGE_LIST="$(
    "${COLCON[@]}" list --base-paths src \
        | awk -F '\t' '
            $3 == "(ros.ament_cmake)" ||
            $3 == "(ros.cmake)" ||
            $3 == "(cmake)" {
                print $1
            }
        '
)"

if [[ -z "$PACKAGE_LIST" ]]; then
    printf '[SKIP] No CMake packages found.\n'
    exit 0
fi

mapfile -t PACKAGES <<< "$PACKAGE_LIST"

printf '\n\033[1;38;5;208m%s C/C++ Tests\033[0m\n' '🚀 BURC Launchpad'
printf '=============================\n\n'

printf '[INFO] Selected CMake packages:\n'
printf '  - %s\n' "${PACKAGES[@]}"
printf '\n'

# Verify that each selected package has been built.
for package in "${PACKAGES[@]}"; do
    if [[ ! -f "build/${package}/CMakeCache.txt" ]]; then
        printf '[FAIL] Package %s has not been built.\n' "$package" >&2
        printf '       Fix: Run make build before make test.\n' >&2
        exit 1
    fi
done

# Remove previously generated test results so that stale
# reports cannot be mistaken for fresh test executions.
for package in "${PACKAGES[@]}"; do
    rm -rf "build/${package}/test_results"
done

# Execute CMake-registered tests.
"${COLCON[@]}" test \
    --base-paths src \
    --merge-install \
    --packages-select "${PACKAGES[@]}" \
    --event-handlers console_direct+ \
    --return-code-on-test-failure

# Aggregate the generated test reports.
"${COLCON[@]}" test-result --verbose

printf '\n[SUCCESS] C/C++ testing complete.\n'
