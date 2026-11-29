#!/usr/bin/env bash

# ============================================================
# MODIFY WITH CAUTION!
#
# TITLE: BURC Launchpad Liftoff
# DESCRIPTION: Standardized container startup and execution
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
#
# NOTES:
#   Liftoff activates the project execution environment
#   and transfers control to the requested process.
#
#   Development containers may start without a compiled
#   ROS workspace. Production containers may not.
# ============================================================

set -e

# Activate the standardized execution environment.
source /usr/local/bin/launchpad-env.sh

# Production containers require a compiled workspace.
if [[ "${LAUNCHPAD_ENV:-}" != "development" ]]; then
    if [[ ! -f /workspace/install/local_setup.bash ]]; then
        printf '[FAIL] Production ROS workspace missing.\n' >&2
        exit 1
    fi
fi

# Transfer control to the requested process, preserving
# Docker's process and signal handling.
exec "$@"