#!/usr/bin/env bash

# ============================================================
# TITLE: BURC Launchpad C/C++ Formatting
# AUTHOR: Cole H. Shaigec
# DATE: November 2026
# MAINTAINERS: Boston University Robotics Club
#
# Usage:
#   bash scripts/cpp-format.sh
#   bash scripts/cpp-format.sh --check
# ============================================================

set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

case "${1:-}" in
    "")
        OPTIONS=(-i)
        ;;
    --check)
        OPTIONS=(--dry-run --Werror)
        ;;
    *)
        printf 'Usage: %s [--check]\n' "$0" >&2
        exit 1
        ;;
esac

find src -type f \
    \( -name '*.c'   \
    -o -name '*.cc'  \
    -o -name '*.cpp' \
    -o -name '*.cxx' \
    -o -name '*.h'   \
    -o -name '*.hh'  \
    -o -name '*.hpp' \
    -o -name '*.hxx' \
    \) \
    -exec clang-format --style=file "${OPTIONS[@]}" {} +

printf '[SUCCESS] C/C++ formatting operation complete.\n'