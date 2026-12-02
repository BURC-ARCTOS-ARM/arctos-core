#!/usr/bin/env bash
set -Eeuo pipefail

display=:99
novnc_root=/usr/share/novnc
url=${ARCTOS_RVIZ_URL:-http://localhost:6080/vnc.html?autoconnect=true\&resize=scale\&path=websockify}
backend=${ARCTOS_RVIZ_DISPLAY_BACKEND:-browser}
pid_file=${ARCTOS_RVIZ_PID_FILE:-}
tmpdir=$(mktemp -d "${TMPDIR:-/tmp}/arctos-rviz.XXXXXX")
child_pid=
pids=()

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
    for pid in "${pids[@]}"; do
        kill -TERM "${pid}" 2>/dev/null || true
    done
    for pid in "${pids[@]}"; do
        wait "${pid}" 2>/dev/null || true
    done
    if [[ -d ${tmpdir} ]]; then
        for log in "${tmpdir}"/*.log; do
            [[ -s ${log} ]] && { printf '\nRViz browser service log (%s):\n' "${log##*/}"; cat "${log}"; }
        done
        rm -rf "${tmpdir}"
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

fail() {
    printf 'RViz browser display startup failed: %s\n' "$*" >&2
    exit 1
}

for executable in Xvfb; do
    command -v "${executable}" >/dev/null || fail "required executable ${executable} is missing; rebuild the development container with make setup"
done
if [[ ${backend} == browser ]]; then
    for executable in x11vnc websockify python3; do
        command -v "${executable}" >/dev/null || fail "required executable ${executable} is missing; rebuild the development container with make setup"
    done
    [[ -f ${novnc_root}/vnc.html ]] || fail "noVNC client was not found at ${novnc_root}/vnc.html"
elif [[ ${backend} != virtual ]]; then
    fail "unsupported display backend '${backend}' for Xvfb renderer"
fi

Xvfb "${display}" -screen 0 1600x1000x24 -nolisten tcp -ac +extension GLX \
    >"${tmpdir}/xvfb.log" 2>&1 &
pids+=("$!")
export DISPLAY=${display}
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb

for _ in {1..100}; do
    kill -0 "${pids[0]}" 2>/dev/null || fail "Xvfb exited; see its startup log"
    [[ -S /tmp/.X11-unix/X99 ]] && break
    sleep 0.1
done
[[ -S /tmp/.X11-unix/X99 ]] || fail "Xvfb did not create display ${display} within 10 seconds"

if [[ ${backend} == browser ]]; then
    x11vnc -display "${display}" -rfbport 5900 -localhost -nopw -forever -shared \
        -quiet >"${tmpdir}/vnc.log" 2>&1 &
    pids+=("$!")
    websockify --web="${novnc_root}" 0.0.0.0:6080 127.0.0.1:5900 \
        >"${tmpdir}/websockify.log" 2>&1 &
    pids+=("$!")

    ready=false
    for _ in {1..200}; do
        kill -0 "${pids[1]}" 2>/dev/null || fail "x11vnc exited; see its startup log"
        kill -0 "${pids[2]}" 2>/dev/null || fail "noVNC websockify exited; see its startup log"
        if python3 -c 'import urllib.request; urllib.request.urlopen("http://127.0.0.1:6080/vnc.html", timeout=0.3).read(128)' \
            >/dev/null 2>&1; then
            ready=true
            break
        fi
        sleep 0.1
    done
    [[ ${ready} == true ]] || fail "noVNC HTTP endpoint did not become ready on port 6080 within 20 seconds"

    printf '\n\033[1;32mARCTOS RViz browser URL:\033[0m\n\n  %s\n\n' "${url}"
    printf 'Keep this terminal running; close the session with Ctrl+C.\n\n'
else
    printf 'RViz is rendering on container-local Xvfb (DISPLAY=%s); this display is intentionally not exposed.\n' "${display}"
fi

"$@" &
child_pid=$!
wait "${child_pid}"
