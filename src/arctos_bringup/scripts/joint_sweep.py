#!/usr/bin/env python3
"""Exercise the installed arm trajectory controller on GenericSystem."""

import math
import time
import xml.etree.ElementTree as ET
from collections.abc import Callable

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

_JOINTS = ("X_joint", "Y_joint", "Z_joint", "A_joint", "B_joint", "C_joint")
_TIMEOUT = 30.0
_TOLERANCE = 0.005


def wait_until(node: Node, condition: Callable[[], bool], failure: str) -> None:
    deadline = time.monotonic() + _TIMEOUT
    while rclpy.ok() and time.monotonic() < deadline:
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError(failure)


def await_result[Result](node: Node, future: Future[Result], failure: str) -> Result:
    rclpy.spin_until_future_complete(node, future, timeout_sec=_TIMEOUT)
    result = future.result() if future.done() else None
    if result is None:
        raise RuntimeError(failure)
    return result


def run(node: Node) -> None:
    positions: dict[str, float] = {}
    robot_description = ""

    def joint_state(message: JointState) -> None:
        positions.update(zip(message.name, message.position, strict=True))

    def description(message: String) -> None:
        nonlocal robot_description
        robot_description = message.data

    node.create_subscription(JointState, "/joint_states", joint_state, 10)
    node.create_subscription(
        String,
        "/robot_description",
        description,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    transforms = Buffer()
    listener = TransformListener(transforms, node)
    controller_service = node.create_client(ListControllers, "/controller_manager/list_controllers")
    action = ActionClient(node, FollowJointTrajectory, "/arctos_controller/follow_joint_trajectory")
    wait_until(
        node,
        lambda: (
            bool(robot_description)
            and all(math.isfinite(positions.get(joint, math.nan)) for joint in _JOINTS)
            and bool(transforms.can_transform("world", "Link_6_1", Time()))
        ),
        "Timed out waiting for robot description, finite joint states and arm TF",
    )

    robot = ET.fromstring(robot_description)
    plugins = [plugin.text for plugin in robot.findall("ros2_control/hardware/plugin")]
    if plugins != ["mock_components/GenericSystem"]:
        raise RuntimeError(f"Expected only GenericSystem, got {plugins}")

    if not controller_service.wait_for_service(timeout_sec=_TIMEOUT):
        raise RuntimeError("Controller manager service is unavailable")

    def controllers_active() -> bool:
        controllers = await_result(
            node,
            controller_service.call_async(ListControllers.Request()),
            "Controller query timed out",
        )
        active = {
            controller.name for controller in controllers.controller if controller.state == "active"
        }
        return {"joint_state_broadcaster", "arctos_controller"} <= active

    wait_until(
        node, controllers_active, "The arm controller and state broadcaster did not activate"
    )
    if not action.wait_for_server(timeout_sec=_TIMEOUT):
        raise RuntimeError("Arm trajectory action is unavailable")

    wait_until(
        node,
        lambda: any(
            name == "/get_planning_scene" for name, _ in node.get_service_names_and_types()
        ),
        "MoveIt planning scene service is unavailable",
    )
    if node.declare_parameter("wait_for_rviz", False).value is True:
        wait_until(
            node,
            lambda: node.count_subscribers("/monitored_planning_scene") > 0,
            "RViz did not subscribe to the MoveIt planning scene",
        )

    initial = [positions[name] for name in _JOINTS]
    target = initial.copy()
    seconds = 3
    for index, name in enumerate(_JOINTS):
        limits = robot.find(f"./joint[@name='{name}']/limit")
        if limits is None:
            raise RuntimeError(f"Missing {name} limits")
        lower, upper, velocity = (
            float(limits.attrib[key]) for key in ("lower", "upper", "velocity")
        )
        if name == "X_joint":
            target[index] += 0.15 if initial[index] + 0.15 <= upper else -0.15
            if velocity <= 0.0:
                raise RuntimeError("The base velocity limit must be positive")
            seconds = max(seconds, math.ceil(2.0 * abs(target[index] - initial[index]) / velocity))
        if not lower <= initial[index] <= upper or not lower <= target[index] <= upper:
            raise RuntimeError(f"The measured or target position for {name} exceeds its limits")
    if seconds >= _TIMEOUT:
        raise RuntimeError("The base velocity limit cannot accommodate the demo timeout")

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(_JOINTS)
    # Zero endpoint velocities give smooth interpolation with a bounded peak speed.
    goal.trajectory.points = [
        JointTrajectoryPoint(positions=initial, velocities=[0.0] * len(initial)),
        JointTrajectoryPoint(
            positions=target,
            velocities=[0.0] * len(target),
            time_from_start=Duration(sec=seconds),
        ),
    ]
    handle = await_result(node, action.send_goal_async(goal), "Trajectory goal request timed out")
    if not handle.accepted:
        raise RuntimeError("Arm trajectory goal was rejected")
    try:
        outcome = await_result(node, handle.get_result_async(), "Trajectory completion timed out")
    except RuntimeError:
        await_result(node, handle.cancel_goal_async(), "Trajectory cancellation timed out")
        raise

    if (
        outcome.status != GoalStatus.STATUS_SUCCEEDED
        or outcome.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL
    ):
        raise RuntimeError(f"Trajectory failed with status {outcome.status}: {outcome.result}")
    wait_until(
        node,
        lambda: all(
            abs(positions[name] - expected) <= _TOLERANCE
            for name, expected in zip(_JOINTS, target, strict=True)
        ),
        "Final joint states did not match the trajectory",
    )
    node.get_logger().info(
        f"Joint sweep passed: X_joint {initial[0]:.3f} -> {positions['X_joint']:.3f} rad"
    )
    listener.unregister()


def main() -> int:
    rclpy.init()
    node = Node("joint_sweep")
    try:
        run(node)
        return 0
    except (RuntimeError, ValueError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
