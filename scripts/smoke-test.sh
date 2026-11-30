#!/usr/bin/env bash

# Validate the installed Lyrical workspace without access to physical hardware.
set -euo pipefail

for package in arctos_application arctos_bringup arctos_description arctos_hardware_interface arctos_moveit_config; do
    ros2 pkg prefix "$package" >/dev/null
    printf '[PASS] ROS package %s\n' "$package"
done

/opt/venv/bin/python - <<'PY'
import ctypes
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_path
from ament_index_python.resources import get_resource
from arctos_application.protocols.virtual_can import decode_frame, encode_frame

description = get_package_share_path("arctos_description")
xacro = str(description / "urdf" / "arctos.xacro")
robot = ET.fromstring(subprocess.check_output(["xacro", xacro]))
assert [plugin.text for plugin in robot.findall("ros2_control/hardware/plugin")] == [
    "mock_components/GenericSystem"
]
for mesh in robot.iter("mesh"):
    prefix = "package://arctos_description/"
    uri = mesh.attrib["filename"]
    assert uri.startswith(prefix) and (description / uri.removeprefix(prefix)).is_file(), uri

hardware = "arctos_hardware_interface"
index, prefix = get_resource("hardware_interface__pluginlib__plugin", hardware)
plugin = ET.parse(Path(prefix) / index.strip()).getroot().find("class")
assert plugin is not None and plugin.attrib["name"] == "arctos_interface/ArctosInterface"
ctypes.CDLL(f"{get_package_prefix(hardware)}/lib/lib{hardware}.so")
print("[PASS] Installed meshes, default mock description, CAN codec and hardware plugin")
PY

log_file="$(mktemp)"
ros2 launch arctos_bringup bringup_launch.py mode:=sim scenario:=joint_sweep >"$log_file" 2>&1 &
launch_pid=$!

cleanup() {
    local exit_code=$?
    trap - EXIT
    kill -TERM "$launch_pid" 2>/dev/null || true
    for ((attempt=0; attempt<20; attempt++)); do
        if ! kill -0 "$launch_pid" 2>/dev/null; then
            break
        fi
        sleep 0.25
    done
    kill -KILL "$launch_pid" 2>/dev/null || true
    wait "$launch_pid" 2>/dev/null || true
    if ((exit_code != 0)); then
        cat "$log_file"
    fi
    rm -f "$log_file"
    exit "$exit_code"
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

for ((attempt=0; attempt<90; attempt++)); do
    if ! kill -0 "$launch_pid" 2>/dev/null || grep -qF "process has died" "$log_file"; then
        printf '[FAIL] A required simulation process exited unexpectedly.\n' >&2
        exit 1
    fi
    if grep -F "Joint sweep passed" "$log_file"; then
        exit 0
    fi
    sleep 1
done

printf '[FAIL] Timed out waiting for the simulated arm trajectory.\n' >&2
exit 1
