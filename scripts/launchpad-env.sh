#!/usr/bin/env bash

# ============================================================
# MODIFY WITH CAUTION!
#
# TITLE: BURC Launchpad Environment
# DESCRIPTION: Canonical ROS 2 environment activation
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
#
# USAGE:
#   source /usr/local/bin/launchpad-env.sh
#
# OPTIONS:
#   --underlay-only  Skip project workspace overlay.
#
# NOTES:
#   This script must be sourced rather than executed.
#   Environment activation does not install dependencies
#   or build the project workspace.
# ============================================================

_launchpad_activate() {
    local underlay="/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash"
    local venv="/opt/venv/bin/activate"
    local overlay="/workspace/install/local_setup.bash"

    if [[ ! -f "$underlay" ]]; then
        printf '[FAIL] ROS underlay missing: %s\n' "$underlay" >&2
        return 1
    fi

    source "$underlay" || return 1

    if [[ ! -f "$venv" ]]; then
        printf '[FAIL] Python environment missing: %s\n' "$venv" >&2
        return 1
    fi

    source "$venv" || return 1

    if [[ "${1:-}" != "--underlay-only" ]]; then
        if [[ -f "$overlay" ]]; then
            source "$overlay" || return 1
        fi
    fi

    return 0
}

_launchpad_activate "$@"