"""Keep optional ROS launch arguments out of host-side Make commands when unset."""

import os
import pty
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
_EMPTY_ARGUMENT = re.compile(r"(?:^|\s)[\w]+:=(?=\s|$)")


def make_output(*arguments: str) -> str:
    make = shutil.which("make")
    if make is None:
        pytest.skip("Make is required to test runtime argument construction")
    return subprocess.check_output([make, "-n", "LAUNCHPAD_ENV=", *arguments], cwd=REPO, text=True)


def make_command(*arguments: str) -> str:
    output = make_output(*arguments)
    return next(line for line in output.splitlines() if "ros2 launch arctos_bringup" in line)


@pytest.mark.parametrize(
    "arguments",
    [
        ("sim",),
        ("sim", "SCENARIO=joint_sweep"),
        ("sim", "BACKEND=can", "SCENARIO=joint_sweep"),
        ("sim", "BACKEND=can", "SCENARIO=multi_joint_sweep"),
        ("sim", "BACKEND=can", "SCENARIO=moveit_sweep"),
        ("sim", "BACKEND=can", "SCENARIO=pick_and_place"),
        ("sim", "SCENARIO=figure8"),
    ],
)
def test_documented_sim_commands_do_not_emit_empty_launch_arguments(
    arguments: tuple[str, ...],
) -> None:
    command = make_command(*arguments)
    assert not _EMPTY_ARGUMENT.search(command), command
    assert "emulator_config:=" not in command


def test_explicit_emulator_configuration_is_forwarded() -> None:
    command = make_command("sim", "BACKEND=can", "EMULATOR_CONFIG=/tmp/motor-faults.json")
    assert 'emulator_config:="/tmp/motor-faults.json"' in command


def test_rviz_flag_sets_display_environment_and_launch_argument() -> None:
    arguments = ("sim", "RVIZ=1", "SCENARIO=joint_sweep")
    command = make_command(*arguments)
    assert "scripts/visualization_host.py" in command
    assert '--backend "auto"' in command
    assert '--open-browser "1"' in command
    assert "use_rviz:=true" in command
    assert "repeat_scenario:=true" in command


def test_rviz_without_a_scenario_keeps_interactive_launch_valid() -> None:
    command = make_command("sim", "RVIZ=1")
    assert "use_rviz:=true" in command
    assert "repeat_scenario:=false" in command


def test_pick_and_place_selects_dedicated_rviz_profile_and_scenario() -> None:
    command = make_command("sim", "BACKEND=can", "RVIZ=1", "SCENARIO=pick_and_place")
    assert 'scenario:="pick_and_place"' in command
    assert "use_rviz:=true" in command
    assert "visualization_host.py" in command


def test_rviz_browser_is_disabled_for_headless_commands() -> None:
    command = make_command("sim", "RVIZ=0")
    assert "visualization_host.py" not in command
    assert "repeat_scenario:=false" in command


def test_display_backend_and_browser_suppression_are_forwarded() -> None:
    command = make_command(
        "sim", "RVIZ=1", "DISPLAY_BACKEND=browser", "OPEN_BROWSER=0", "RVIZ_DISPLAY=:4"
    )
    assert '--backend "browser"' in command
    assert '--open-browser "0"' in command
    assert '--display ":4"' in command


def test_hardware_interface_is_omitted_when_unset_and_forwarded_when_set() -> None:
    default_command = make_command("run-hardware")
    assert not _EMPTY_ARGUMENT.search(default_command), default_command
    assert "can_interface:=" not in default_command

    configured_command = make_command("run-hardware", "CAN_INTERFACE=can0")
    assert 'can_interface:="can0"' in configured_command


def test_noninteractive_sim_keeps_compose_exec_without_tty() -> None:
    command = make_command("sim")
    assert "docker compose exec -T dev /usr/local/bin/liftoff" in command


@pytest.mark.skipif(os.name != "posix", reason="PTY argument construction is Unix-specific")
def test_interactive_sim_requests_compose_tty_for_signal_forwarding() -> None:
    make = shutil.which("make")
    if make is None:
        pytest.skip("Make is required to test runtime argument construction")
    master, slave = pty.openpty()
    try:
        output = subprocess.check_output(
            [make, "-n", "LAUNCHPAD_ENV=", "sim"], cwd=REPO, stdin=slave, text=True
        )
    finally:
        os.close(master)
        os.close(slave)
    command = next(line for line in output.splitlines() if "ros2 launch arctos_bringup" in line)
    assert "docker compose exec dev /usr/local/bin/liftoff" in command
    assert "docker compose exec -T" not in command
