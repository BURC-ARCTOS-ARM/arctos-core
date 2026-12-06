#!/usr/bin/env python3
"""Resolve and run host-facing RViz display delivery for the dev container."""

from __future__ import annotations

import argparse
import os
import platform
import shutil
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request
from collections.abc import Sequence
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
NATIVE_COMPOSE = REPO / "compose.rviz-native.yaml"


def _display_socket(display: str) -> Path | None:
    token = display.rsplit(":", 1)[-1].split(".", 1)[0]
    if not token.isdigit():
        return None
    socket_dir = Path(os.environ.get("RVIZ_X11_SOCKET_DIR", "/tmp/.X11-unix"))
    return socket_dir / f"X{token}"


def native_display_available(display: str | None, system: str | None = None) -> bool:
    """Check an actual X11 endpoint, rather than inferring support from the OS."""
    system = system or sys.platform
    display = display or os.environ.get("DISPLAY")
    if not display:
        return False
    if system == "darwin":
        # Explicit XQuartz/TCP forwarding remains available to users who have
        # configured RVIZ_DISPLAY. Auto mode still prefers the browser on macOS.
        return bool(os.environ.get("RVIZ_DISPLAY"))
    endpoint = _display_socket(display)
    if endpoint and endpoint.exists() and endpoint.is_socket():
        return True
    return bool(os.environ.get("RVIZ_DISPLAY") and "." not in display)


def resolve_backend(
    requested: str,
    display: str | None = None,
    system: str | None = None,
) -> str:
    """Return browser/native/virtual, raising for unsupported explicit choices."""
    system = system or sys.platform
    if requested not in {"auto", "native", "browser", "virtual"}:
        raise ValueError(
            f"invalid DISPLAY_BACKEND={requested!r}; choose auto, native, browser, or virtual"
        )
    if requested != "auto":
        if requested == "native" and not native_display_available(display, system):
            raise RuntimeError(
                "DISPLAY_BACKEND=native was requested, but no usable X11 display was detected. "
                "Set RVIZ_DISPLAY to a reachable display or use DISPLAY_BACKEND=browser."
            )
        return requested
    if system == "darwin":
        return "browser"
    if native_display_available(display, system):
        return "native"
    print(
        "RViz display auto-selection: no compatible host X11 display detected; using browser display.",
        file=sys.stderr,
    )
    return "browser"


def browser_command(system: str | None = None) -> list[str] | None:
    """Construct the host's default-browser opener command."""
    system = system or sys.platform
    if system == "darwin":
        return ["open"] if shutil.which("open") else None
    if system.startswith("linux"):
        if os.environ.get("WSL_DISTRO_NAME") or "microsoft" in platform.release().lower():
            return ["cmd.exe", "/c", "start", ""] if shutil.which("cmd.exe") else None
        return ["xdg-open"] if shutil.which("xdg-open") else None
    if system == "win32":
        return ["cmd", "/c", "start", ""] if shutil.which("cmd") else None
    return None


def _compose_environment(backend: str, display: str | None) -> dict[str, str]:
    env = os.environ.copy()
    base_files = [entry for entry in env.get("COMPOSE_FILE", "").split(os.pathsep) if entry]
    if not base_files:
        base_files = [str(REPO / "compose.yaml")]
    if backend == "native":
        if str(NATIVE_COMPOSE) not in base_files:
            base_files.append(str(NATIVE_COMPOSE))
        env["COMPOSE_FILE"] = os.pathsep.join(base_files)
        env["RVIZ_DISPLAY"] = display or os.environ.get("DISPLAY", "")
        env["RVIZ_X11_SOCKET_DIR"] = os.environ.get("RVIZ_X11_SOCKET_DIR", "/tmp/.X11-unix")
        env["RVIZ_XAUTHORITY"] = os.environ.get("XAUTHORITY", "/dev/null")
    else:
        env["COMPOSE_FILE"] = os.pathsep.join(base_files)
    return env


def _add_display_wrapper(
    command: Sequence[str], backend: str, url: str, pid_file: str
) -> list[str]:
    result = list(command)
    try:
        ros_index = result.index("ros2")
    except ValueError as error:
        raise ValueError("runtime command must contain the ros2 executable") from error
    if backend in {"browser", "virtual"}:
        display_env = f"ARCTOS_RVIZ_DISPLAY_BACKEND={backend}"
        wrapper = [
            "env",
            display_env,
            f"ARCTOS_RVIZ_URL={url}",
            f"ARCTOS_RVIZ_PID_FILE={pid_file}",
            "bash",
            "scripts/rviz-browser.sh",
        ]
        result[ros_index:ros_index] = wrapper
    elif backend == "native":
        display = os.environ.get("RVIZ_DISPLAY") or os.environ.get("DISPLAY", "")
        result[ros_index:ros_index] = [
            "env",
            f"DISPLAY={display}",
            "QT_QPA_PLATFORM=xcb",
            "LIBGL_ALWAYS_SOFTWARE=1",
            f"ARCTOS_RVIZ_PID_FILE={pid_file}",
            "bash",
            "scripts/rviz-native.sh",
        ]
    return result


def _wait_for_endpoint(url: str, process: subprocess.Popen[bytes], timeout: float = 25.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            return False
        try:
            with urllib.request.urlopen(url, timeout=0.4) as response:
                if response.status == 200:
                    return True
        except urllib.error.URLError:
            pass
        except TimeoutError:
            pass
        except OSError:
            pass
        time.sleep(0.1)
    return False


def _open_browser(url: str, system: str | None = None) -> bool:
    opener = browser_command(system)
    if opener is None:
        print(
            "Could not find a host browser launcher; open this URL manually:", url, file=sys.stderr
        )
        return False
    try:
        print("Opening the noVNC URL in the host's default browser.", flush=True)
        process = subprocess.Popen(
            [*opener, url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        try:
            status = process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            return True
        if status:
            print(
                f"Browser launcher exited with status {status}; open this URL manually: {url}",
                file=sys.stderr,
            )
            return False
    except OSError as error:
        print(
            f"Could not open the browser ({error}); open this URL manually: {url}", file=sys.stderr
        )
        return False
    return True


def _signal_remote_wrapper(pid_file: str, env: dict[str, str]) -> None:
    """Signal only the wrapper created by this invocation inside the container."""
    result = None
    for _ in range(5):
        try:
            result = subprocess.run(
                ["docker", "compose", "exec", "-T", "dev", "cat", pid_file],
                cwd=REPO,
                env=env,
                capture_output=True,
                text=True,
                check=False,
                timeout=1,
            )
        except subprocess.TimeoutExpired:
            return
        if result.returncode == 0:
            break
        time.sleep(0.1)
    if result is None:
        return
    if result.returncode:
        return
    remote_pid = result.stdout.strip()
    if remote_pid.isdigit():
        try:
            subprocess.run(
                ["docker", "compose", "exec", "-T", "dev", "kill", "-INT", remote_pid],
                cwd=REPO,
                env=env,
                check=False,
                timeout=2,
            )
        except subprocess.TimeoutExpired:
            return


def _wait_for_remote_cleanup(pid_file: str, env: dict[str, str], timeout: float = 20.0) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            result = subprocess.run(
                ["docker", "compose", "exec", "-T", "dev", "test", "-e", pid_file],
                cwd=REPO,
                env=env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
                timeout=1,
            )
        except subprocess.TimeoutExpired:
            return False
        if result.returncode:
            return True
        time.sleep(0.2)
    return False


def run_host(
    command: Sequence[str],
    requested_backend: str = "auto",
    url: str = "http://localhost:6080/vnc.html?autoconnect=true&resize=scale&path=websockify",
    open_browser: bool = True,
    display: str | None = None,
    system: str | None = None,
    prepare_compose: bool = True,
) -> int:
    backend = resolve_backend(requested_backend, display, system)
    print(f"RViz display backend: {backend}", flush=True)
    env = _compose_environment(backend, display)
    if prepare_compose:
        prepared = subprocess.run(
            ["docker", "compose", "up", "-d", "dev"], cwd=REPO, env=env, check=False
        )
        if prepared.returncode:
            return prepared.returncode
    pid_file = f"/tmp/arctos-rviz-host-{os.getpid()}.pid"
    wrapped = _add_display_wrapper(command, backend, url, pid_file)
    # Keep the runtime in the terminal's process group so Docker Compose can
    # forward its normal interactive Ctrl+C to the in-container launch tree.
    process = subprocess.Popen(wrapped, cwd=REPO, env=env)
    try:
        if backend == "browser":
            if not _wait_for_endpoint(url.split("?", 1)[0], process):
                print("RViz browser endpoint did not become ready before timeout.", file=sys.stderr)
                if process.poll() is None:
                    _signal_remote_wrapper(pid_file, env)
                status = process.wait()
                _wait_for_remote_cleanup(pid_file, env)
                return status
            if open_browser:
                _open_browser(url, system)
        return process.wait()
    except KeyboardInterrupt:
        # The terminal may already have interrupted the local Compose client;
        # that does not guarantee its remote exec process received the signal.
        _signal_remote_wrapper(pid_file, env)
        try:
            status = process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            process.send_signal(signal.SIGTERM)
            status = process.wait(timeout=5)
        if not _wait_for_remote_cleanup(pid_file, env):
            print(
                "RViz wrapper cleanup exceeded its deadline; inspect the dev container.",
                file=sys.stderr,
            )
        return status


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--backend", default="auto", choices=("auto", "native", "browser", "virtual")
    )
    parser.add_argument(
        "--display", default=os.environ.get("RVIZ_DISPLAY") or os.environ.get("DISPLAY")
    )
    parser.add_argument(
        "--url",
        default=os.environ.get(
            "RVIZ_URL",
            "http://localhost:6080/vnc.html?autoconnect=true&resize=scale&path=websockify",
        ),
    )
    parser.add_argument(
        "--open-browser", choices=("0", "1"), default=os.environ.get("OPEN_BROWSER", "1")
    )
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("a runtime command is required after --")
    try:
        return run_host(command, args.backend, args.url, args.open_browser == "1", args.display)
    except (RuntimeError, ValueError) as error:
        print(f"RViz display configuration error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
