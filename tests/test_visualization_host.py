"""Host-side display selection and browser command regression coverage."""

import socket
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import visualization_host as host  # noqa: E402


def test_auto_prefers_browser_on_macos() -> None:
    assert host.resolve_backend("auto", system="darwin") == "browser"


def test_auto_prefers_native_only_when_x11_socket_exists(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("RVIZ_X11_SOCKET_DIR", str(tmp_path))
    monkeypatch.delenv("DISPLAY", raising=False)
    assert host.resolve_backend("auto", display=":7", system="linux") == "browser"

    socket_path = tmp_path / "X7"
    listener = socket.socket(socket.AF_UNIX)
    listener.bind(str(socket_path))
    try:
        assert host.resolve_backend("auto", display=":7", system="linux") == "native"
    finally:
        listener.close()
        socket_path.unlink()


def test_explicit_native_without_display_fails_instead_of_falling_back(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("RVIZ_DISPLAY", raising=False)
    with pytest.raises(RuntimeError, match="DISPLAY_BACKEND=native was requested"):
        host.resolve_backend("native", system="linux")


@pytest.mark.parametrize(
    ("system", "expected"),
    [
        ("darwin", ["open"]),
        ("linux", ["xdg-open"]),
        ("win32", ["cmd", "/c", "start", ""]),
    ],
)
def test_browser_launcher_command_is_host_platform_specific(
    system: str, expected: list[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    # Isolate non-WSL Linux behavior from hosts running under a WSL2 kernel
    monkeypatch.delenv("WSL_DISTRO_NAME", raising=False)
    monkeypatch.setattr(host.platform, "release", lambda: "6.8.0-generic")
    monkeypatch.setattr(host.shutil, "which", lambda executable: f"/bin/{executable}")
    assert host.browser_command(system) == expected


def test_display_delivery_wrapper_preserves_ros_launch_command() -> None:
    command = ["docker", "compose", "exec", "dev", "liftoff", "ros2", "launch", "x"]
    assert host._add_display_wrapper(command, "virtual", "http://localhost:6080", "/tmp/pid") == [
        "docker",
        "compose",
        "exec",
        "dev",
        "liftoff",
        "env",
        "ARCTOS_RVIZ_DISPLAY_BACKEND=virtual",
        "ARCTOS_RVIZ_URL=http://localhost:6080",
        "ARCTOS_RVIZ_PID_FILE=/tmp/pid",
        "bash",
        "scripts/rviz-browser.sh",
        "ros2",
        "launch",
        "x",
    ]


def test_native_compose_receives_explicit_display(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("DISPLAY", ":0")
    env = host._compose_environment("native", ":2")
    assert env["RVIZ_DISPLAY"] == ":2"
    assert env["COMPOSE_FILE"].endswith("compose.rviz-native.yaml")


@pytest.mark.parametrize("open_browser", [True, False])
def test_browser_endpoint_opens_once_only_when_enabled(
    open_browser: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    opened: list[str] = []

    class FakeResult:
        returncode = 0

    class FakeProcess:
        def poll(self) -> None:
            return None

        def wait(self, timeout: float | None = None) -> int:
            return 0

    monkeypatch.setattr(host.subprocess, "run", lambda *args, **kwargs: FakeResult())
    monkeypatch.setattr(host.subprocess, "Popen", lambda *args, **kwargs: FakeProcess())
    monkeypatch.setattr(host, "_wait_for_endpoint", lambda *args, **kwargs: True)
    monkeypatch.setattr(host, "_open_browser", lambda url, system=None: opened.append(url) or True)

    status = host.run_host(
        ["ros2", "launch", "test"],
        requested_backend="browser",
        url="http://localhost:6080/vnc.html",
        open_browser=open_browser,
        system="darwin",
    )
    assert status == 0
    assert opened == (["http://localhost:6080/vnc.html"] if open_browser else [])
