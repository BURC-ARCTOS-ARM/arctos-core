"""
BURC Launchpad — Application Entry Point

Establishes the runtime context and manages the
application's outermost lifecycle.
"""

import os

import rclpy
from rclpy.executors import ExternalShutdownException

from robot_application.application import Application
from robot_application.composition import compose
from robot_application.execution_mode import ExecutionMode


def main() -> None:
    mode: ExecutionMode = ExecutionMode(os.environ.get("LAUNCHPAD_MODE", ExecutionMode.SIM.value))
    rclpy.init()

    try:
        application: Application = compose(mode=mode)

        try:
            application.run()
        except KeyboardInterrupt, ExternalShutdownException:
            pass
        finally:
            application.shutdown()

    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
