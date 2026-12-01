"""Run a userspace virtual CAN bus over IPv4 unicast UDP."""

import argparse
import math
import select
import signal
import socket
from contextlib import suppress
from time import monotonic
from types import FrameType, TracebackType
from typing import Self

from arctos_application.protocols.virtual_can import MessageType, decode_frame


class VirtualCanBroker:
    """Forward data frames to registered endpoints in a single processing loop."""

    def __init__(self, address: tuple[str, int] = ("127.0.0.1", 0)) -> None:
        socket.inet_pton(socket.AF_INET, address[0])
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind(address)
            self._socket.setblocking(False)
        except BaseException:
            self._socket.close()
            raise
        self._participants: set[tuple[str, int]] = set()

    @property
    def address(self) -> tuple[str, int]:
        return self._socket.getsockname()

    def _deliver(self, datagram: bytes, destination: tuple[str, int]) -> None:
        # Failure to deliver to one peer must not stop the bus.
        with suppress(OSError):
            self._socket.sendto(datagram, destination)

    def step(self, timeout: float = 0.0) -> bool:
        """Process one datagram. Return False on timeout or after closure."""
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("Broker timeout must be finite and nonnegative")
        if self._socket.fileno() < 0:
            return False
        if not select.select([self._socket], [], [], timeout)[0]:
            return False
        try:
            datagram, sender = self._socket.recvfrom(15)
        except BlockingIOError:
            return False

        if datagram == bytes([MessageType.REGISTER]):
            self._participants.add(sender)
            self._deliver(bytes([MessageType.REGISTER_ACK]), sender)
        elif datagram == bytes([MessageType.UNREGISTER]):
            self._participants.discard(sender)
        elif sender in self._participants:
            try:
                decode_frame(datagram)
            except ValueError:
                return True
            for destination in self._participants - {sender}:
                self._deliver(datagram, destination)
        return True

    def close(self) -> None:
        """Release the listening socket. Call from the processing thread."""
        self._socket.close()
        self._participants.clear()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="IPv4 bind address")
    parser.add_argument("--port", type=int, default=29500, help="UDP port (0 for ephemeral)")
    args = parser.parse_args()
    stop_after: float | None = None

    def stop(signum: int, frame: FrameType | None) -> None:
        nonlocal stop_after
        if stop_after is None:
            # Keep the bus available briefly while ros2_control performs its
            # bounded disable-and-verify lifecycle callback.
            stop_after = monotonic() + 1.5

    with VirtualCanBroker((args.host, args.port)) as broker:
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        host, port = broker.address
        print(f"READY {host} {port}", flush=True)
        while stop_after is None or monotonic() < stop_after:
            broker.step(0.1)


if __name__ == "__main__":
    main()
