"""Exercise the installed production plugin and MKS client over a real virtual bus."""

import json
import os
import select
import socket
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest

from arctos_application.adapters.udp_can import UdpCanTransport
from arctos_application.interfaces.can_transport import CanFrame

_ROOT = Path(__file__).resolve().parents[2]
_PROBE = _ROOT / "build/arctos_hardware_interface/mks_udp_probe"
_LOOPBACK = "127.0.0.1"
_READ_POSITION = CanFrame(1, bytes.fromhex("31 32"))
_READ_ENABLED = CanFrame(1, bytes.fromhex("3a 3b"))
_POSITION_ZERO = CanFrame(1, bytes.fromhex("31 00 00 00 00 00 00 32"))
_POSITION_MINUS_TWO = CanFrame(1, bytes.fromhex("31 ff ff ff ff ff fe 2b"))


@contextmanager
def child(*args: str) -> Iterator[subprocess.Popen[bytes]]:
    with subprocess.Popen(
        args,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        bufsize=0,
        env={**os.environ, "RCUTILS_LOGGING_USE_STDOUT": "0"},
    ) as process:
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)


def line(process: subprocess.Popen[bytes]) -> str:
    assert process.stdout is not None
    deadline = time.monotonic() + 5
    output = bytearray()
    while True:
        remaining = deadline - time.monotonic()
        assert remaining > 0 and select.select([process.stdout], [], [], remaining)[0], process.args
        byte = process.stdout.read(1)
        assert byte, f"Process exited before reporting success: {process.args}"
        if byte == b"\n":
            return output.decode().strip()
        output.extend(byte)


@contextmanager
def broker() -> Iterator[tuple[subprocess.Popen[bytes], int]]:
    with child(sys.executable, "-m", "arctos_application.emulators.can_broker", "--port", "0") as p:
        ready, host, port = line(p).split()
        assert (ready, host) == ("READY", _LOOPBACK)
        yield p, int(port)


def verify_probe_available() -> None:
    assert os.access(_PROBE, os.X_OK), "Run make build to build the test probe"


@pytest.mark.integration
def test_mks_client_over_udp() -> None:
    verify_probe_available()
    with (
        broker() as (relay, port),
        UdpCanTransport((_LOOPBACK, port)) as responder,
        child(str(_PROBE), "transaction", str(port)) as probe,
    ):
        assert responder.receive(2) == _READ_POSITION
        responder.send(CanFrame(1, _POSITION_MINUS_TWO.data, is_extended_id=True))
        responder.send(CanFrame(1, bytes.fromhex("31 00")))
        responder.send(_POSITION_MINUS_TWO)
        assert line(probe) == "POSITION -2"
        assert responder.receive(2) == _READ_POSITION
        assert line(probe) == "TIMEOUT"
        responder.close()
        relay.terminate()
        assert relay.wait(timeout=3) == 0
        assert probe.stdin is not None
        probe.stdin.write(b"broker stopped\n")
        probe.stdin.flush()
        assert line(probe) == "TRANSPORT_ERROR"
        assert probe.wait(timeout=3) == 0


@pytest.mark.integration
def test_installed_plugin_lifecycle_over_udp() -> None:
    verify_probe_available()
    with (
        broker() as (_, port),
        UdpCanTransport((_LOOPBACK, port)) as responder,
        child(str(_PROBE), "plugin", str(port)) as probe,
    ):
        assert responder.receive(3) == CanFrame(1, bytes.fromhex("f3 01 f5"))
        responder.send(CanFrame(1, bytes.fromhex("f3 01 f5")))
        assert responder.receive(2) == _READ_ENABLED
        responder.send(CanFrame(1, bytes.fromhex("3a 01 3c")))
        assert responder.receive(2) == _READ_POSITION
        responder.send(_POSITION_ZERO)
        assert responder.receive(2) == _READ_POSITION
        responder.send(_POSITION_MINUS_TWO)
        assert responder.receive(2) == CanFrame(1, bytes.fromhex("32 33"))
        responder.send(CanFrame(1, bytes.fromhex("32 ff 88 ba")))
        assert responder.receive(2) == CanFrame(1, bytes.fromhex("f5 01 2c 0a 00 00 01 2e"))
        assert responder.receive(2) == CanFrame(1, bytes.fromhex("f3 00 f4"))
        responder.send(CanFrame(1, bytes.fromhex("f3 01 f5")))
        assert responder.receive(2) == _READ_ENABLED
        responder.send(CanFrame(1, bytes.fromhex("3a 00 3b")))
        # The probe reopens the transport, then verifies disablement in on_shutdown too.
        assert responder.receive(2) == CanFrame(1, bytes.fromhex("f3 00 f4"))
        responder.send(CanFrame(1, bytes.fromhex("f3 01 f5")))
        assert responder.receive(2) == _READ_ENABLED
        responder.send(CanFrame(1, bytes.fromhex("3a 00 3b")))
        assert line(probe) == "PLUGIN_OK"
        assert probe.wait(timeout=3) == 0


@pytest.mark.integration
@pytest.mark.parametrize(
    "parameters",
    [
        {"can_interface": "can0"},
        {"can_transport": "other"},
        {"can_transport": "socketcan"},
        {"can_transport": "udp", "can_broker_host": "localhost", "can_broker_port": "1"},
        {"can_transport": "udp", "can_broker_host": _LOOPBACK, "can_broker_port": "1trailing"},
        {"can_transport": "udp", "can_broker_host": _LOOPBACK, "can_broker_port": "65536"},
        {
            "can_transport": "udp",
            "can_broker_host": _LOOPBACK,
            "can_broker_port": "{port}",
            "can_interface": "can0",
        },
    ],
)
def test_plugin_rejects_invalid_configuration(parameters: dict[str, str]) -> None:
    verify_probe_available()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as silent:
        silent.bind((_LOOPBACK, 0))
        port = silent.getsockname()[1]
        xml = "".join(
            f"<param name='{name}'>{value.format(port=port)}</param>"
            for name, value in parameters.items()
        )
        with child(str(_PROBE), "invalid", str(port), xml) as probe:
            assert line(probe) == "REJECTED"
            assert probe.wait(timeout=3) == 0
        assert not select.select([silent], [], [], 0)[0]


@pytest.mark.integration
def test_plugin_configure_fails_with_unavailable_broker() -> None:
    verify_probe_available()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as silent:
        silent.bind((_LOOPBACK, 0))
        with child(str(_PROBE), "unavailable", str(silent.getsockname()[1])) as probe:
            assert line(probe) == "UNAVAILABLE"
            assert probe.wait(timeout=3) == 0


@pytest.mark.integration
def test_installed_xacro_can_transport_parameters() -> None:
    package_share = subprocess.check_output(
        ["ros2", "pkg", "prefix", "--share", "arctos_description"], text=True, timeout=5
    ).strip()
    xacro = str(Path(package_share) / "urdf/arctos.xacro")

    def hardware(*arguments: str) -> ET.Element:
        xml = subprocess.check_output(["xacro", xacro, *arguments], timeout=5)
        element = ET.fromstring(xml).find("ros2_control/hardware")
        assert element is not None
        return element

    mock = hardware()
    assert mock.findtext("plugin") == "mock_components/GenericSystem"
    physical = hardware("use_mock_hardware:=false", "can_interface:=can0")
    assert physical.findtext("param[@name='can_transport']") == "socketcan"
    assert physical.findtext("param[@name='can_interface']") == "can0"
    udp = hardware(
        "use_mock_hardware:=false",
        "can_transport:=udp",
        "can_broker_host:=127.0.0.1",
        "can_broker_port:=29500",
    )
    assert udp.findtext("plugin") == "arctos_interface/ArctosInterface"
    assert udp.findtext("param[@name='can_transport']") == "udp"
    assert udp.findtext("param[@name='can_broker_host']") == _LOOPBACK
    assert udp.findtext("param[@name='can_broker_port']") == "29500"
    assert udp.find("param[@name='can_interface']") is None


@pytest.mark.integration
@pytest.mark.parametrize(
    ("case", "config_value", "expected"),
    [
        ("nominal", {"1": {"initial_counts": 4096}}, "TIMING "),
        ("delayed-ready", {"1": {"initial_counts": 4096, "startup_delay": 0.15}}, "TIMING "),
        (
            "rejected-enable",
            {"1": {"reject_enable": True}},
            "ACTIVATION_REJECTED_ROLLBACK_CONFIRMED",
        ),
        ("partial-enable", {"2": {"reject_enable": True}}, "PARTIAL_ACTIVATION_ROLLBACK_CONFIRMED"),
        (
            "missing-enable-ack",
            {"2": {"suppress_enable_ack": True}},
            "PARTIAL_ACTIVATION_ROLLBACK_CONFIRMED",
        ),
        (
            "missing-encoder-feedback",
            {"2": {"suppress_position": True}},
            "PARTIAL_ACTIVATION_ROLLBACK_CONFIRMED",
        ),
        (
            "communication-loss-after-motion",
            {
                "1": {
                    "initial_counts": 4096,
                    "drop_position_responses_after_move": 1,
                    "silence_after_move_delay": 0.5,
                }
            },
            "FEEDBACK_LOSS_DETECTED_DISABLE_UNCONFIRMED",
        ),
        (
            "mechanical-stall-after-motion",
            {"1": {"initial_counts": 4096, "stall_on_move": True}},
            "MOTION_REJECTED_STALL_FEEDBACK_STATIONARY",
        ),
    ],
    ids=[
        "nominal",
        "delayed-ready",
        "rejected-enable",
        "partial-enable",
        "missing-enable-ack",
        "missing-encoder-feedback",
        "communication-loss-after-motion",
        "mechanical-stall-after-motion",
    ],
)
def test_production_plugin_with_stateful_emulator(
    tmp_path: Path, case: str, config_value: dict[str, dict[str, object]], expected: str
) -> None:
    verify_probe_available()
    share = subprocess.check_output(
        ["ros2", "pkg", "prefix", "--share", "arctos_description"], text=True, timeout=5
    ).strip()
    config = tmp_path / "config.json"
    config.write_text(json.dumps(config_value))
    with broker() as (_, port):
        urdf = tmp_path / "arctos.urdf"
        urdf.write_bytes(
            subprocess.check_output(
                [
                    "xacro",
                    str(Path(share) / "urdf/arctos.xacro"),
                    "use_mock_hardware:=false",
                    "can_transport:=udp",
                    "can_broker_host:=127.0.0.1",
                    f"can_broker_port:={port}",
                ],
                timeout=5,
            )
        )
        with child(
            sys.executable,
            "-m",
            "arctos_application.emulators.mks_bus",
            "--broker-port",
            str(port),
            "--urdf",
            str(urdf),
            "--config",
            str(config),
        ) as emulator:
            assert line(emulator) == "READY 1 2 3 4 5 6"
            mode = "emulator" if expected == "TIMING " else "emulator-blocked"
            if case in ("partial-enable", "missing-enable-ack", "missing-encoder-feedback"):
                mode = "emulator-partial"
            elif case == "communication-loss-after-motion":
                mode = "emulator-feedback-loss"
            elif case == "mechanical-stall-after-motion":
                mode = "emulator-stalled"
            with child(str(_PROBE), mode, str(port), str(urdf)) as probe:
                output = line(probe)
                if expected != "TIMING ":
                    assert output == expected
                else:
                    assert output.startswith("TIMING ")
                    print(
                        f"ARM64 loopback median/max ms (transaction, six-motor poll): {output[7:]}"
                    )
                assert line(probe) == "PLUGIN_OK"
                assert probe.wait(timeout=3) == 0


@pytest.mark.integration
def test_emulator_bus_multimotor_motion_stall_and_silence(tmp_path: Path) -> None:
    config = tmp_path / "config.json"
    config.write_text(json.dumps({"2": {"stall_on_move": True}, "3": {"silent": True}}))
    with (
        broker() as (_, port),
        child(
            sys.executable,
            "-m",
            "arctos_application.emulators.mks_bus",
            "--broker-port",
            str(port),
            "--config",
            str(config),
            "--motor-id",
            "1",
            "--motor-id",
            "2",
            "--motor-id",
            "3",
        ) as emulator,
        UdpCanTransport((_LOOPBACK, port)) as client,
    ):
        assert line(emulator) == "READY 1 2 3"

        def send(can_id: int, payload: str) -> None:
            client.send(CanFrame(can_id, bytes.fromhex(payload)))

        send(3, "31 34")
        send(4, "31 35")
        send(1, "f3 01 f5")
        assert client.receive(1) == CanFrame(1, bytes.fromhex("f3 01 f5"))
        send(2, "f3 01 f6")
        assert client.receive(1) == CanFrame(2, bytes.fromhex("f3 01 f6"))
        send(2, "f5 00 3c 00 00 40 00 73")
        assert client.receive(1) == CanFrame(2, bytes.fromhex("f5 00 f7"))
        send(2, "3e 40")
        assert client.receive(1) == CanFrame(2, bytes.fromhex("3e 01 41"))
        send(2, "31 33")
        assert client.receive(1) == CanFrame(2, bytes.fromhex("31 00 00 00 00 00 00 33"))
        send(1, "f5 00 3c 00 00 40 00 72")
        assert client.receive(1) == CanFrame(1, bytes.fromhex("f5 01 f7"))
        send(1, "31 32")
        frame = client.receive(1)
        assert frame is not None and frame.arbitration_id == 1 and frame.data[0] == 0x31
        assert 0 <= int.from_bytes(frame.data[1:-1], "big", signed=True) < 16384
        # The motion completes during a receive with no requests in flight.
        assert client.receive(2) == CanFrame(1, bytes.fromhex("f5 02 f8"))
        assert client.receive(0.02) is None
