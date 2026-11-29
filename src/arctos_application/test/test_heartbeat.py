"""Unit tests for the pure heartbeat application service."""

from arctos_application.services.heartbeat import HeartbeatService


def test_first_heartbeat() -> None:
    service: HeartbeatService = HeartbeatService()

    assert service.tick() == 1


def test_heartbeat_sequence() -> None:
    service: HeartbeatService = HeartbeatService()

    assert service.tick() == 1
    assert service.tick() == 2
    assert service.tick() == 3


def test_service_instances_are_independent() -> None:
    first: HeartbeatService = HeartbeatService()
    second: HeartbeatService = HeartbeatService()

    assert first.tick() == 1
    assert first.tick() == 2
    assert second.tick() == 1
