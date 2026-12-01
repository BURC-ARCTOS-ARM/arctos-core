"""Exercise broker and Python adapter on ephemeral loopback sockets."""

import select
import socket
import time
from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from threading import Event

import pytest

from arctos_application.adapters.udp_can import UdpCanTransport
from arctos_application.emulators.can_broker import VirtualCanBroker
from arctos_application.interfaces.can_transport import CanFrame
from arctos_application.protocols.virtual_can import encode_frame

_REGISTER = b"\x01"
_UNREGISTER = b"\x02"
_ACK = b"\x04"


@contextmanager
def running_broker() -> Iterator[VirtualCanBroker]:
    with VirtualCanBroker() as broker, ThreadPoolExecutor(1) as executor:
        stop = Event()

        def run() -> None:
            while not stop.is_set():
                broker.step(0.025)

        worker = executor.submit(run)
        try:
            yield broker
        finally:
            stop.set()
            worker.result(timeout=2)


def test_broker_membership_invalid_packets_and_shutdown() -> None:
    with (
        VirtualCanBroker() as broker,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as observer,
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as third,
    ):
        address = broker.address
        for peer in (sender, observer, third):
            peer.connect(address)
            peer.settimeout(1)
        frame = encode_frame(CanFrame(0x123, b"\xff"))

        def step(peer: socket.socket, message: bytes) -> None:
            peer.send(message)
            assert broker.step(1)

        def assert_empty(peer: socket.socket) -> None:
            assert not select.select([peer], [], [], 0)[0]

        assert not broker.step()
        assert not broker.step(0.01)
        for peer in (sender, sender, observer, third):
            step(peer, _REGISTER)
            assert peer.recv(64) == _ACK
        for malformed in (b"", _REGISTER + b"\x00", _ACK, frame + b"\x00", b"\x03"):
            step(sender, malformed)
        assert_empty(observer)
        assert_empty(third)

        step(sender, frame)
        assert observer.recv(64) == frame
        assert third.recv(64) == frame
        assert_empty(sender)
        step(observer, _UNREGISTER)
        step(observer, _UNREGISTER)
        step(observer, frame)
        assert_empty(sender)
        assert_empty(third)
        step(third, frame)
        assert sender.recv(64) == frame
        assert_empty(observer)

        broker.close()
        broker.close()
        assert not broker.step()
    with VirtualCanBroker(address) as rebound:
        assert rebound.address == address


def test_python_transports_exchange_without_self_reception() -> None:
    with (
        running_broker() as broker,
        UdpCanTransport(broker.address) as first,
        UdpCanTransport(broker.address) as second,
        UdpCanTransport(broker.address) as observer,
    ):
        assert first.receive() is None
        standard = CanFrame(1, b"")
        extended = CanFrame(0x1FFFFFFF, bytes(range(8)), True)
        first.send(standard)
        assert second.receive(1) == standard
        assert observer.receive(1) == standard
        start = time.monotonic()
        assert first.receive(0.01) is None
        assert time.monotonic() - start >= 0.01
        second.send(extended)
        assert first.receive(1) == extended
        assert observer.receive(1) == extended
        assert second.receive() is None

        address = observer.address
        observer.close()
        observer.close()
        with pytest.raises(OSError):
            observer.send(standard)
        with pytest.raises(OSError):
            observer.receive()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(address)


def test_registration_retries_and_receive_discards_unexpected_datagrams() -> None:
    valid = CanFrame(0x7FF, b"\x11")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as fake, ThreadPoolExecutor(1) as worker:
        fake.bind(("127.0.0.1", 0))
        fake.settimeout(2)

        def reply() -> None:
            data, peer = fake.recvfrom(64)
            assert data == _REGISTER
            fake.sendto(_ACK + b"\x00", peer)
            assert fake.recvfrom(64) == (_REGISTER, peer)
            fake.sendto(_ACK, peer)
            for packet in (b"", b"\x03", _ACK, encode_frame(valid) + b"\x00", encode_frame(valid)):
                fake.sendto(packet, peer)
            assert fake.recvfrom(64) == (_UNREGISTER, peer)

        future = worker.submit(reply)
        with UdpCanTransport(
            fake.getsockname(), registration_timeout=0.25, registration_attempts=3
        ) as participant:
            assert participant.receive(1) == valid
            assert participant.receive(0.01) is None
        future.result(timeout=3)


def test_failed_registration_releases_socket() -> None:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as silent:
        silent.bind(("127.0.0.1", 0))
        silent.settimeout(1)
        with pytest.raises(TimeoutError, match="did not acknowledge"):
            UdpCanTransport(
                silent.getsockname(), registration_timeout=0.015, registration_attempts=2
            )
        data, participant = silent.recvfrom(64)
        assert data == _REGISTER
        assert silent.recvfrom(64) == (_REGISTER, participant)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(participant)
