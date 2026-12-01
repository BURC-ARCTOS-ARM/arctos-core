"""Classical CAN transport over a registered IPv4 UDP endpoint."""

import math
import select
import socket
import time
from types import TracebackType
from typing import Self

from arctos_application.interfaces.can_transport import CanFrame
from arctos_application.protocols.virtual_can import MessageType, decode_frame, encode_frame


class UdpCanTransport:
    """Connect to a broker. Use each instance from one thread at a time."""

    def __init__(
        self,
        broker_address: tuple[str, int],
        local_address: tuple[str, int] = ("127.0.0.1", 0),
        *,
        registration_timeout: float = 0.25,
        registration_attempts: int = 3,
    ) -> None:
        if (
            not math.isfinite(registration_timeout)
            or registration_timeout <= 0
            or registration_attempts < 1
        ):
            raise ValueError("Registration requires a positive timeout and at least one attempt")
        if not 1 <= broker_address[1] <= 65535:
            raise ValueError("Broker port must be in 1..65535")
        for host, _ in (broker_address, local_address):
            socket.inet_pton(socket.AF_INET, host)

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind(local_address)
            self._socket.connect(broker_address)
            self._socket.setblocking(False)
            self._register(registration_timeout, registration_attempts)
        except BaseException:
            self.close()
            raise

    @property
    def address(self) -> tuple[str, int]:
        """Return the bound local address, including the assigned port."""
        return self._socket.getsockname()

    def _register(self, timeout: float, attempts: int) -> None:
        for _ in range(attempts):
            deadline = time.monotonic() + timeout
            try:
                self._socket.send(bytes([MessageType.REGISTER]))
                while (remaining := deadline - time.monotonic()) > 0:
                    if not select.select([self._socket], [], [], remaining)[0]:
                        break
                    if self._socket.recv(15) == bytes([MessageType.REGISTER_ACK]):
                        return
            except BlockingIOError, ConnectionRefusedError:
                continue
        raise TimeoutError("Virtual CAN broker did not acknowledge registration")

    def send(self, frame: CanFrame) -> None:
        """Send one CAN frame. A closed transport raises OSError."""
        self._socket.send(encode_frame(frame))

    def receive(self, timeout: float = 0.0) -> CanFrame | None:
        """Read a valid frame, returning None by the deadline or on an empty poll."""
        if self._socket.fileno() < 0:
            raise OSError("UDP CAN transport is closed")
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("Receive timeout must be finite and nonnegative")
        deadline = time.monotonic() + timeout
        # Bound a nonblocking drain even if invalid datagrams keep arriving.
        budget = 64 if timeout == 0 else None
        while budget is None or budget > 0:
            remaining = deadline - time.monotonic()
            if timeout and remaining <= 0:
                break
            if not select.select([self._socket], [], [], max(0.0, remaining))[0]:
                break
            try:
                return decode_frame(self._socket.recv(15))
            except BlockingIOError:
                break
            except ValueError:
                if budget is not None:
                    budget -= 1
        return None

    def close(self) -> None:
        """Best-effort deregistration and idempotent release."""
        if self._socket.fileno() >= 0:
            try:
                self._socket.send(bytes([MessageType.UNREGISTER]))
            except OSError:
                pass
            finally:
                self._socket.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.close()
