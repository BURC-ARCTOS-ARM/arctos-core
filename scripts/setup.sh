#!/usr/bin/env bash

# ============================================================
# MODIFY WITH CAUTION!
#
# TITLE: BURC Launchpad Setup
# DESCRIPTION: Provision project development dependencies
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
#
# NOTES:
#   Python dependencies are synchronized against uv.lock.
#   ROS dependencies are resolved from package.xml files.
#
#   This operation does not build the project workspace.
# ============================================================

set -eo pipefail

cd /workspace

if [[ "${LAUNCHPAD_ENV:-}" != "development" ]]; then
    printf '[FAIL] Setup requires the Launchpad development environment.\n' >&2
    exit 1
fi

source /usr/local/bin/launchpad-env.sh --underlay-only

printf '\nBURC Launchpad Setup\n'
printf '====================\n'

# ------------------------------------------------------------
# Python dependencies
# ------------------------------------------------------------

printf '\n[1/2] Synchronizing Python dependencies...\n'

uv sync \
    --locked \
    --no-install-project

# ------------------------------------------------------------
# ROS dependencies
# ------------------------------------------------------------

printf '\n[2/2] Resolving ROS dependencies...\n'

# Launchpad currently uses a root-based development container.
# The rosdep cache is container-local, so the standard warning
# about running rosdep update as root is expected.
#
# Restrict updates to the mandated ROS distribution.
# Suppress irrelevant messages about skipped distributions
# while preserving warnings, errors, and update progress.
rosdep update --rosdistro "${ROS_DISTRO}" \
    | sed '/^Skip distro /d'

apt-get update

rosdep install \
    --from-paths /workspace/src \
    --ignore-src \
    --rosdistro "${ROS_DISTRO}" \
    -y

# ------------------------------------------------------------
# Completion
# ------------------------------------------------------------

printf '\n[SUCCESS] Launchpad project setup complete.\n'