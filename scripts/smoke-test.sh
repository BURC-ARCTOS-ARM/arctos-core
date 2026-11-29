#!/usr/bin/env bash

# ============================================================
# TITLE: BURC Launchpad Production Smoke Test
# DESCRIPTION: Validate the assembled production environment
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
#
# NOTES:
# Production smoke tests must never require or actuate
# physical hardware.
#
# Downstream projects should adapt these tests to their
# application-specific runtime acceptance requirements.
# ============================================================

set -euo pipefail

printf '\n\033[1;38;5;208m%s Production Smoke Test\033[0m\n' '🚀 BURC Launchpad'
printf '=======================================\n\n'

# Verify package discovery through the installed ROS overlay.
for package in \
    robot_application \
    robot_cpp \
    robot_description \
    robot_bringup
do
    ros2 pkg prefix "$package" >/dev/null

    printf '[PASS] ROS package: %s\n' "$package"
done

# Verify the production Python environment.
/opt/venv/bin/python -c '
import rclpy
import robot_application
'

printf '[PASS] Production Python imports\n'

# Start the application in simulation mode and capture
# its output for subsequent behavioural verification.
LOG_FILE="$(mktemp)"

ros2 launch robot_bringup bringup_launch.py mode:=sim \
    >"$LOG_FILE" 2>&1 &

LAUNCH_PID=$!

# Ensure application shutdown is bounded. A smoke test
# must never hang indefinitely while cleaning up processes.
cleanup() {
    local exit_code=$?

    trap - EXIT

    printf '\n[INFO] Shutting down simulation...\n'

    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
        kill -TERM "$LAUNCH_PID" 2>/dev/null || true

        # Allow up to five seconds for graceful termination.
        for ((attempt=1; attempt<=10; attempt++)); do
            if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
                break
            fi

            sleep 0.5
        done

        # Escalate if graceful termination failed.
        if kill -0 "$LAUNCH_PID" 2>/dev/null; then
            printf '[WARN] Forcing application termination.\n'

            kill -KILL "$LAUNCH_PID" 2>/dev/null || true
        fi
    fi

    wait "$LAUNCH_PID" 2>/dev/null || true

    printf '\n--- Application output ---\n'
    cat "$LOG_FILE"

    rm -f "$LOG_FILE"

    if [[ "$exit_code" -eq 0 ]]; then
        printf '\n[SUCCESS] Production smoke test passed.\n'
    fi

    exit "$exit_code"
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Wait for evidence of successful communication between
# the Python heartbeat publisher and C++ subscriber.
for ((attempt=1; attempt<=30; attempt++)); do
    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        printf '[FAIL] Application terminated unexpectedly.\n' >&2
        exit 1
    fi

    if grep -q 'Received heartbeat' "$LOG_FILE"; then
        printf '[PASS] ROS inter-node communication\n'
        exit 0
    fi

    sleep 1
done

printf '[FAIL] Timed out waiting for heartbeat communication.\n' >&2
exit 1
