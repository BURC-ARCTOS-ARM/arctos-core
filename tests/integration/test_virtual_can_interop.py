"""Use a real broker and independent C++ and Python participant processes."""

import os
import select
import subprocess
import sys
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest

from arctos_application.adapters.udp_can import UdpCanTransport
from arctos_application.interfaces.can_transport import CanFrame
from arctos_application.protocols.virtual_can import encode_frame

_ROOT = Path(__file__).resolve().parents[2]
_OBSERVER = """
import sys
from arctos_application.adapters.udp_can import UdpCanTransport
from arctos_application.protocols.virtual_can import decode_frame, encode_frame

with UdpCanTransport(("127.0.0.1", int(sys.argv[1]))) as participant:
    print("READY", flush=True)
    for line in sys.stdin:
        command = line.strip()
        if command == "receive":
            frame = participant.receive(2)
            print("NONE" if frame is None else encode_frame(frame).hex(), flush=True)
        elif command.startswith("send "):
            participant.send(decode_frame(bytes.fromhex(command[5:])))
            print("OK", flush=True)
        elif command == "close":
            participant.close()
            print("CLOSED", flush=True)
            break
        else:
            raise ValueError(command)
"""


@contextmanager
def process(*command: str) -> Iterator[subprocess.Popen[str]]:
    with subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1
    ) as child:
        try:
            yield child
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=3)


def response(child: subprocess.Popen[str]) -> str:
    assert child.stdout is not None
    assert select.select([child.stdout], [], [], 5)[0], f"Peer {child.args} stopped responding"
    line = child.stdout.readline()
    assert line, f"Peer {child.args} closed output (status {child.poll()})"
    return line.strip()


def request(child: subprocess.Popen[str], command: str) -> str:
    assert child.stdin is not None
    child.stdin.write(command + "\n")
    child.stdin.flush()
    return response(child)


@pytest.mark.integration
def test_cross_process_virtual_can() -> None:
    cpp_peer = _ROOT / "build/arctos_can/virtual_can_test_peer"
    assert os.access(cpp_peer, os.X_OK), "Run make build to compile the C++ test peer"
    with process(
        sys.executable, "-m", "arctos_application.emulators.can_broker", "--port", "0"
    ) as broker:
        ready, host, port = response(broker).split()
        assert (ready, host) == ("READY", "127.0.0.1")

        with (
            process(str(cpp_peer), port) as cpp,
            UdpCanTransport((host, int(port))) as python,
            process(sys.executable, "-c", _OBSERVER, port) as observer,
        ):
            assert response(cpp) == "READY"
            assert response(observer) == "READY"
            for frame in (CanFrame(0x7FF, b""), CanFrame(0x1FFFFFFF, bytes(range(8)), True)):
                wire = encode_frame(frame).hex()
                python.send(frame)
                assert request(cpp, "receive") == wire
                assert request(observer, "receive") == wire
                assert python.receive() is None

                assert request(cpp, f"send {wire}") == "OK"
                assert python.receive(2) == frame
                assert request(observer, "receive") == wire

            assert request(cpp, "close") == "CLOSED"
            assert cpp.wait(timeout=3) == 0
            with process(sys.executable, "-c", _OBSERVER, port) as late:
                assert response(late) == "READY"
                frame = CanFrame(0x123, b"\xab")
                wire = encode_frame(frame).hex()
                assert request(observer, f"send {wire}") == "OK"
                assert python.receive(2) == frame
                assert request(late, "receive") == wire
                assert request(late, "close") == "CLOSED"
                assert late.wait(timeout=3) == 0
            assert request(observer, "close") == "CLOSED"
            assert observer.wait(timeout=3) == 0

        broker.terminate()
        assert broker.wait(timeout=3) == 0
