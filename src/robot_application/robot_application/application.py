"""
BURC Launchpad — Application

Coordinates application execution and manages the
lifecycle of its constituent components.
"""

from collections.abc import Callable, Sequence
from contextlib import ExitStack

from rclpy.executors import Executor
from rclpy.node import Node


class Application:
    """Top-level owner of the application's runtime components."""

    def __init__(
        self,
        nodes: Sequence[Node],
        executor: Executor,
        cleanup_callbacks: Sequence[Callable[[], None]] = (),
    ) -> None:
        self._resources: ExitStack = ExitStack()

        for callback in cleanup_callbacks:
            self._resources.callback(callback)

        self._nodes: tuple[Node, ...] = tuple(nodes)
        self._executor: Executor = executor

    def run(self) -> None:
        """Execute the application."""

        for node in self._nodes:
            self._executor.add_node(node)

        self._executor.spin()

    def shutdown(self) -> None:
        try:
            try:
                self._executor.shutdown()
            finally:
                for node in reversed(self._nodes):
                    node.destroy_node()
        finally:
            self._resources.close()
