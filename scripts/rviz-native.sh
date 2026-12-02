#!/usr/bin/env bash
set -Eeuo pipefail

pid_file=${ARCTOS_RVIZ_PID_FILE:-}
child_pid=

cleanup() {
    local status=$?
    trap - EXIT INT TERM
    if [[ -n ${child_pid} ]] && kill -0 "${child_pid}" 2>/dev/null; then
        kill -INT "${child_pid}" 2>/dev/null || true
        for _ in {1..50}; do
            kill -0 "${child_pid}" 2>/dev/null || break
            sleep 0.1
        done
        if kill -0 "${child_pid}" 2>/dev/null; then
            kill -TERM "${child_pid}" 2>/dev/null || true
        fi
        wait "${child_pid}" 2>/dev/null || true
    fi
    [[ -z ${pid_file} ]] || rm -f "${pid_file}"
    return "${status}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ -n ${pid_file} ]]; then
    printf '%s\n' "$$" >"${pid_file}"
fi

"$@" &
child_pid=$!
wait "${child_pid}"
