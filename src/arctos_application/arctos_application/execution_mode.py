"""
Application execution modes.

Execution mode determines which external dependency
implementations are instantiated by the composition root.

It is independent of the Launchpad development or
production environment.
"""

from enum import StrEnum


class ExecutionMode(StrEnum):
    """Supported application execution modes."""

    SIM = "sim"
    HARDWARE = "hardware"
