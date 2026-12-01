#!/usr/bin/env python3
"""Plan and execute a small two-joint MoveIt goal from measured joint states."""

import time
import xml.etree.ElementTree as ET
from collections.abc import Callable

import rclpy
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import String

_JOINTS = ("X_joint", "Y_joint", "Z_joint", "A_joint", "B_joint", "C_joint")
_MOVED = ("X_joint", "A_joint")
_TIMEOUT = 45.0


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
    samples: list[dict[str, float]] = []
    sample_times: list[float] = []
    description = ""

    def on_joint_state(message: JointState) -> None:
        positions.update(zip(message.name, message.position, strict=True))
        samples.append(dict(positions))
        sample_times.append(time.monotonic())

    def on_description(message: String) -> None:
        nonlocal description
        description = message.data

    node.create_subscription(JointState, "/joint_states", on_joint_state, 10)
    node.create_subscription(
        String,
        "/robot_description",
        on_description,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    action = ActionClient(node, MoveGroup, "/move_action")
    manager = node.create_client(ListControllers, "/controller_manager/list_controllers")
    wait_until(
        node,
        lambda: bool(description) and all(name in positions for name in _JOINTS),
        "Timed out waiting for robot description and encoder-derived joint states",
    )
    if not manager.wait_for_service(timeout_sec=_TIMEOUT):
        raise RuntimeError("Controller manager service is unavailable")

    def controllers_active() -> bool:
        response = await_result(
            node, manager.call_async(ListControllers.Request()), "Controller query timed out"
        )
        active = {item.name for item in response.controller if item.state == "active"}
        return {"joint_state_broadcaster", "arctos_controller"} <= active

    wait_until(node, controllers_active, "The trajectory controller did not activate")
    if not action.wait_for_server(timeout_sec=_TIMEOUT):
        raise RuntimeError("MoveIt MoveGroup action is unavailable")
    if node.declare_parameter("wait_for_rviz", False).value is True:
        wait_until(
            node,
            lambda: node.count_subscribers("/monitored_planning_scene") > 0,
            "RViz did not subscribe to the MoveIt planning scene",
        )

    robot = ET.fromstring(description)
    initial = dict(positions)
    target = dict(initial)
    for name in _MOVED:
        limit = robot.find(f"./joint[@name='{name}']/limit")
        if limit is None:
            raise RuntimeError(f"Missing limits for {name}")
        lower, upper = float(limit.attrib["lower"]), float(limit.attrib["upper"])
        delta = 0.04
        target[name] += delta if target[name] + delta <= upper else -delta
        if not lower <= target[name] <= upper:
            raise RuntimeError(f"MoveIt target for {name} exceeds the active robot limits")

    constraints = Constraints()
    constraints.name = "bounded_can_sil_sweep"
    for name in _JOINTS:
        constraint = JointConstraint()
        constraint.joint_name = name
        constraint.position = target[name]
        constraint.tolerance_above = 0.005
        constraint.tolerance_below = 0.005
        constraint.weight = 1.0
        constraints.joint_constraints.append(constraint)

    goal = MoveGroup.Goal()
    goal.request.group_name = "arm"
    goal.request.goal_constraints = [constraints]
    goal.request.allowed_planning_time = 8.0
    goal.request.num_planning_attempts = 5
    goal.request.max_velocity_scaling_factor = 0.05
    goal.request.max_acceleration_scaling_factor = 0.05
    goal.planning_options.plan_only = False
    goal.planning_options.replan = False
    handle = await_result(node, action.send_goal_async(goal), "MoveIt goal request timed out")
    if not handle.accepted:
        raise RuntimeError("MoveIt rejected the planning request")
    try:
        outcome = await_result(node, handle.get_result_async(), "MoveIt execution timed out")
    except RuntimeError:
        await_result(node, handle.cancel_goal_async(), "MoveIt cancellation timed out")
        raise
    result = outcome.result
    if (
        outcome.status != GoalStatus.STATUS_SUCCEEDED
        or result.error_code.val != MoveItErrorCodes.SUCCESS
    ):
        raise RuntimeError(f"MoveIt planning or execution failed: {result.error_code.val}")
    if not result.planned_trajectory.joint_trajectory.points:
        raise RuntimeError("MoveIt returned no planned trajectory")

    deadline = time.monotonic() + _TIMEOUT
    while time.monotonic() < deadline:
        if all(abs(positions[name] - target[name]) <= 0.015 for name in _JOINTS):
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    else:
        raise RuntimeError("Final production joint-state feedback missed the MoveIt goal")
    for name in _MOVED:
        if not any(
            min(initial[name], target[name]) + 1e-4
            < sample.get(name, initial[name])
            < max(initial[name], target[name]) - 1e-4
            for sample in samples
        ):
            raise RuntimeError(f"No intermediate feedback was observed for {name}")
    for name in set(_JOINTS) - set(_MOVED):
        if abs(positions[name] - initial[name]) > 0.015:
            raise RuntimeError(f"Non-commanded joint {name} moved unexpectedly")
    if len(sample_times) > 1:
        frequency = (len(sample_times) - 1) / (sample_times[-1] - sample_times[0])
        node.get_logger().info(
            f"Joint-state feedback publication: {len(sample_times)} samples, {frequency:.1f} Hz"
        )
    node.get_logger().info(
        "MoveIt CAN SIL execution passed: "
        + ", ".join(f"{name} {initial[name]:.3f} -> {positions[name]:.3f} rad" for name in _MOVED)
        + f" using {len(result.planned_trajectory.joint_trajectory.points)} planned points"
    )


def main() -> int:
    rclpy.init()
    node = Node("moveit_sweep")
    try:
        run(node)
        return 0
    except (RuntimeError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
