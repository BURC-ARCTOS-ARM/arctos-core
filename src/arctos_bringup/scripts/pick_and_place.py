#!/usr/bin/env python3
"""Repeat a collision-aware, encoder-verified logical pick-and-place cycle."""

from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from collections.abc import Callable
from typing import Protocol

import rclpy
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    ObjectColor,
    PlanningScene,
    PlanningSceneComponents,
    RobotState,
    RobotTrajectory,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetPlanningScene,
    GetPositionFK,
)
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

_ARM_JOINTS = ("X_joint", "Y_joint", "Z_joint", "A_joint", "B_joint", "C_joint")
_EEF_LINK = "Link_6_1"
_GRIPPER_LINK = "Gripper_1"
_TOUCH_LINKS = (_GRIPPER_LINK, "Left_jaw_1", "Right_jaw_1")
_WORKPIECE = "arctos_demo_workpiece"
_PICK_TABLE = "arctos_pick_station"
_PLACE_TABLE = "arctos_place_station"
_CUBE = 0.05
_GRASP_OFFSET_Y = 0.08
_GRASP_OFFSET_Z = -0.015
_TIMEOUT = 45.0


class _ServiceClient(Protocol):
    def wait_for_service(self, *, timeout_sec: float | None = None) -> bool: ...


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


def _distance(left: Pose, right: Pose) -> float:
    return math.sqrt(
        (left.position.x - right.position.x) ** 2
        + (left.position.y - right.position.y) ** 2
        + (left.position.z - right.position.z) ** 2
    )


def _orientation_distance(left: Quaternion, right: Quaternion) -> float:
    dot = abs(left.x * right.x + left.y * right.y + left.z * right.z + left.w * right.w)
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


class PickAndPlace:
    """ROS composition for MoveIt planning, scene ownership and feedback checks."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self.positions: dict[str, float] = {}
        self.last_joint_state = 0.0
        self.description = ""
        node.create_subscription(JointState, "/joint_states", self._on_joint_state, 10)
        node.create_subscription(
            String,
            "/robot_description",
            self._on_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.move_group = ActionClient(node, MoveGroup, "/move_action")
        self.controllers = node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.apply_scene = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.get_scene = node.create_client(GetPlanningScene, "/get_planning_scene")
        self.compute_fk = node.create_client(GetPositionFK, "/compute_fk")

    def _on_joint_state(self, message: JointState) -> None:
        self.positions.update(zip(message.name, message.position, strict=True))
        self.last_joint_state = time.monotonic()

    def _on_description(self, message: String) -> None:
        self.description = message.data

    def _arm_state(self) -> RobotState:
        if not all(name in self.positions for name in _ARM_JOINTS):
            raise RuntimeError(
                "Fresh encoder-derived state for all six arm joints is not available"
            )
        state = RobotState()
        state.joint_state.name = list(_ARM_JOINTS)
        state.joint_state.position = [self.positions[name] for name in _ARM_JOINTS]
        state.is_diff = True
        return state

    def _wait_for_controllers(self) -> None:
        if not self.controllers.wait_for_service(timeout_sec=_TIMEOUT):
            raise RuntimeError("Controller manager service is unavailable")

        def active() -> bool:
            response = await_result(
                self.node,
                self.controllers.call_async(ListControllers.Request()),
                "Controller query timed out",
            )
            names = {item.name for item in response.controller if item.state == "active"}
            return {"joint_state_broadcaster", "arctos_controller"} <= names

        wait_until(self.node, active, "The production trajectory controllers did not activate")

    def _service_ready(self, client: _ServiceClient, name: str) -> None:
        if not client.wait_for_service(timeout_sec=_TIMEOUT):
            raise RuntimeError(f"Required MoveIt service {name} is unavailable")

    def _fk(self) -> Pose:
        request = GetPositionFK.Request()
        request.header.frame_id = "world"
        request.fk_link_names = [_EEF_LINK]
        request.robot_state = self._arm_state()
        response = await_result(
            self.node,
            self.compute_fk.call_async(request),
            "MoveIt forward-kinematics query timed out",
        )
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
            raise RuntimeError(f"MoveIt FK failed: {response.error_code.val}")
        return response.pose_stamped[0].pose

    def _fk_for_joints(self, positions: dict[str, float]) -> Pose:
        request = GetPositionFK.Request()
        request.header.frame_id = "world"
        request.fk_link_names = [_EEF_LINK]
        request.robot_state.joint_state.name = list(_ARM_JOINTS)
        request.robot_state.joint_state.position = [positions[name] for name in _ARM_JOINTS]
        request.robot_state.is_diff = True
        response = await_result(
            self.node,
            self.compute_fk.call_async(request),
            "MoveIt candidate forward-kinematics query timed out",
        )
        if response.error_code.val != MoveItErrorCodes.SUCCESS or not response.pose_stamped:
            raise RuntimeError(f"MoveIt candidate FK failed: {response.error_code.val}")
        return response.pose_stamped[0].pose

    def _scene_request(self, scene: PlanningScene) -> None:
        scene.is_diff = True
        response = await_result(
            self.node,
            self.apply_scene.call_async(ApplyPlanningScene.Request(scene=scene)),
            "MoveIt planning-scene update timed out",
        )
        if not response.success:
            raise RuntimeError("MoveIt rejected a planning-scene update")

    def _get_scene(self) -> PlanningScene:
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES
            | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        )
        response = await_result(
            self.node,
            self.get_scene.call_async(request),
            "MoveIt planning-scene query timed out",
        )
        return response.scene

    def _wait_scene(self, world: set[str], attached: set[str]) -> PlanningScene:
        latest: PlanningScene | None = None

        def ready() -> bool:
            nonlocal latest
            latest = self._get_scene()
            world_names = {item.id for item in latest.world.collision_objects}
            attached_names = {
                item.object.id for item in latest.robot_state.attached_collision_objects
            }
            return world <= world_names and attached <= attached_names

        wait_until(self.node, ready, "MoveIt did not apply the expected collision-scene state")
        assert latest is not None
        return latest

    @staticmethod
    def _box(
        identifier: str, x: float, y: float, z: float, size: tuple[float, float, float]
    ) -> CollisionObject:
        collision = CollisionObject()
        collision.header.frame_id = "world"
        collision.id = identifier
        shape = SolidPrimitive()
        shape.type = SolidPrimitive.BOX
        shape.dimensions = list(size)
        object_pose = Pose()
        object_pose.position.x = x
        object_pose.position.y = y
        object_pose.position.z = z
        object_pose.orientation.w = 1.0
        collision.primitives = [shape]
        collision.primitive_poses = [object_pose]
        collision.operation = CollisionObject.ADD
        return collision

    @staticmethod
    def _color(identifier: str, red: float, green: float, blue: float) -> ObjectColor:
        value = ObjectColor()
        value.id = identifier
        value.color.r = red
        value.color.g = green
        value.color.b = blue
        value.color.a = 1.0
        return value

    def _set_acm_touch(self, allowed: bool, support_station: str | None = None) -> None:
        acm = self._get_scene().allowed_collision_matrix
        original_names = list(acm.entry_names)
        names = original_names.copy()
        if _WORKPIECE not in names:
            names.append(_WORKPIECE)
        support_id = None
        if support_station is not None:
            support_id = _PICK_TABLE if support_station == "A" else _PLACE_TABLE
            if support_id not in names:
                names.append(support_id)
        rows = list(acm.entry_values)
        for row in rows:
            values = list(row.enabled)
            row.enabled = (values + [False] * len(names))[: len(names)]
        while len(rows) < len(names):
            row = AllowedCollisionEntry()
            row.enabled = [False] * len(names)
            rows.append(row)
        rows = rows[: len(names)]
        for link in _TOUCH_LINKS:
            if link not in names:
                continue
            obj_index = names.index(_WORKPIECE)
            link_index = names.index(link)
            rows[obj_index].enabled[link_index] = allowed
            rows[link_index].enabled[obj_index] = allowed
        object_index = names.index(_WORKPIECE)
        for station_table in (_PICK_TABLE, _PLACE_TABLE):
            if station_table not in names:
                continue
            support_index = names.index(station_table)
            touching_support = allowed and station_table == support_id
            rows[object_index].enabled[support_index] = touching_support
            rows[support_index].enabled[object_index] = touching_support
        acm.entry_names = names
        acm.entry_values = rows
        scene = PlanningScene()
        scene.allowed_collision_matrix = acm
        self._scene_request(scene)

    @staticmethod
    def _workpiece_center(eef: Pose) -> Pose:
        center = Pose()
        q = eef.orientation
        local = (0.0, -_GRASP_OFFSET_Y, _GRASP_OFFSET_Z)
        center.position.x = eef.position.x + (
            (1.0 - 2.0 * (q.y * q.y + q.z * q.z)) * local[0]
            + 2.0 * (q.x * q.y - q.w * q.z) * local[1]
            + 2.0 * (q.x * q.z + q.w * q.y) * local[2]
        )
        center.position.y = eef.position.y + (
            2.0 * (q.x * q.y + q.w * q.z) * local[0]
            + (1.0 - 2.0 * (q.x * q.x + q.z * q.z)) * local[1]
            + 2.0 * (q.y * q.z - q.w * q.x) * local[2]
        )
        center.position.z = eef.position.z + (
            2.0 * (q.x * q.z - q.w * q.y) * local[0]
            + 2.0 * (q.y * q.z + q.w * q.x) * local[1]
            + (1.0 - 2.0 * (q.x * q.x + q.y * q.y)) * local[2]
        )
        center.orientation.w = 1.0
        return center

    def _apply_workcell(self, centers: dict[str, Pose]) -> dict[str, float]:
        scene = PlanningScene()
        table_tops: dict[str, float] = {}
        for station, center in centers.items():
            table_id = _PICK_TABLE if station == "A" else _PLACE_TABLE
            table_top = center.position.z - _CUBE / 2.0 - 0.002
            table_tops[station] = table_top
            scene.world.collision_objects.append(
                self._box(
                    table_id,
                    center.position.x,
                    center.position.y,
                    table_top - 0.01,
                    (0.18, 0.18, 0.02),
                )
            )
        center_a = centers["A"]
        scene.world.collision_objects.append(
            self._box(
                _WORKPIECE,
                center_a.position.x,
                center_a.position.y,
                center_a.position.z,
                (_CUBE, _CUBE, _CUBE),
            )
        )
        scene.object_colors = [
            self._color(_PICK_TABLE, 0.22, 0.30, 0.36),
            self._color(_PLACE_TABLE, 0.22, 0.30, 0.36),
            self._color(_WORKPIECE, 0.95, 0.24, 0.055),
        ]
        self._scene_request(scene)
        self._wait_scene({_PICK_TABLE, _PLACE_TABLE, _WORKPIECE}, set())
        return table_tops

    def _move_joints(
        self, target: dict[str, float], target_pose: Pose, label: str
    ) -> RobotTrajectory:
        constraints = Constraints()
        constraints.name = "collision_checked_pick_and_place"
        for name in _ARM_JOINTS:
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = target[name]
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        goal = MoveGroup.Goal()
        goal.request.group_name = "arm"
        goal.request.start_state = self._arm_state()
        goal.request.goal_constraints = [constraints]
        goal.request.allowed_planning_time = 8.0
        goal.request.num_planning_attempts = 5
        goal.request.max_velocity_scaling_factor = 0.05
        goal.request.max_acceleration_scaling_factor = 0.05
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        handle = await_result(
            self.node,
            self.move_group.send_goal_async(goal),
            f"MoveIt {label} request timed out",
        )
        if not handle.accepted:
            raise RuntimeError(f"MoveIt rejected the {label} goal")
        outcome = await_result(
            self.node,
            handle.get_result_async(),
            f"MoveIt {label} planning or execution timed out",
        )
        result = outcome.result
        if (
            outcome.status != GoalStatus.STATUS_SUCCEEDED
            or result.error_code.val != MoveItErrorCodes.SUCCESS
        ):
            raise RuntimeError(f"MoveIt {label} failed: {result.error_code.val}")
        if not result.planned_trajectory.joint_trajectory.points:
            raise RuntimeError(f"MoveIt returned no trajectory for {label}")
        self._verify_pose(target_pose, label, target)
        return result.planned_trajectory

    def _verify_pose(self, target: Pose, label: str, joints: dict[str, float]) -> None:
        deadline = time.monotonic() + _TIMEOUT
        last_sample = self.last_joint_state
        stable_samples = 0
        joint_error = math.inf
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.last_joint_state <= last_sample:
                continue
            last_sample = self.last_joint_state
            joint_error = max(abs(self.positions[name] - joints[name]) for name in _ARM_JOINTS)
            # The controller's default goal tolerance is 0.01 rad. A small
            # margin accommodates encoder quantization while remaining tighter
            # than the 0.025 m FK pose check below.
            if joint_error > 0.015:
                stable_samples = 0
                continue
            actual = self._fk()
            distance = _distance(actual, target)
            angle = _orientation_distance(actual.orientation, target.orientation)
            if distance <= 0.025 and angle <= 0.20:
                stable_samples += 1
                if stable_samples < 3:
                    continue
                self.node.get_logger().info(
                    f"Encoder-derived {label} pose verified: position error {distance:.3f} m, "
                    f"orientation error {angle:.3f} rad, joint error {joint_error:.4f} rad"
                )
                return
            stable_samples = 0
        actual_joints = ", ".join(
            f"{name}={self.positions.get(name, math.nan):.3f}/{joints[name]:.3f}"
            for name in _ARM_JOINTS
        )
        raise RuntimeError(
            f"Encoder-derived end-effector feedback did not reach {label}; "
            f"maximum joint error {joint_error:.4f} rad ({actual_joints})"
        )

    def _attach(self) -> None:
        scene = PlanningScene()
        attached = AttachedCollisionObject()
        attached.link_name = _GRIPPER_LINK
        attached.touch_links = list(_TOUCH_LINKS)
        attached.object = self._box(
            _WORKPIECE, 0.0, -_GRASP_OFFSET_Y, _GRASP_OFFSET_Z, (_CUBE, _CUBE, _CUBE)
        )
        attached.object.header.frame_id = _GRIPPER_LINK
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        self._scene_request(scene)
        self._wait_scene(set(), {_WORKPIECE})
        self.node.get_logger().info("Logical grasp: workpiece attached after verified pickup pose")

    def _detach(self, station: str, expected: Pose) -> None:
        actual_center = self._workpiece_center(self._fk())
        if _distance(actual_center, expected) > 0.03:
            raise RuntimeError(
                f"Encoder-derived workpiece pose is not at station {station}; refusing logical release"
            )

        scene = PlanningScene()
        attached = AttachedCollisionObject()
        attached.object.id = _WORKPIECE
        attached.object.operation = CollisionObject.REMOVE
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        released = self._box(
            _WORKPIECE,
            actual_center.position.x,
            actual_center.position.y,
            actual_center.position.z,
            (_CUBE, _CUBE, _CUBE),
        )
        scene.world.collision_objects = [released]
        self._scene_request(scene)
        self._wait_scene({_WORKPIECE}, set())
        self.node.get_logger().info(
            f"Logical release at station {station}: workpiece center "
            f"({actual_center.position.x:.3f}, {actual_center.position.y:.3f}, "
            f"{actual_center.position.z:.3f}) m from measured FK"
        )

    def _build_stations(
        self,
    ) -> tuple[
        dict[str, dict[str, dict[str, float]]],
        dict[str, dict[str, Pose]],
        dict[str, Pose],
    ]:
        robot = ET.fromstring(self.description)
        limits: dict[str, tuple[float, float]] = {}
        for name in _ARM_JOINTS:
            joint = robot.find(f"./joint[@name='{name}']/limit")
            if joint is None:
                raise RuntimeError(f"The active robot description has no limits for {name}")
            limits[name] = (float(joint.attrib["lower"]), float(joint.attrib["upper"]))

        for yaw in (0.45, 0.40, 0.35):
            approach_configurations = {
                "A": {
                    **self.positions,
                    "X_joint": self.positions["X_joint"] - yaw,
                    "Y_joint": self.positions["Y_joint"] + 0.12,
                    "Z_joint": self.positions["Z_joint"] + 0.08,
                },
                "B": {
                    **self.positions,
                    "X_joint": self.positions["X_joint"] + yaw,
                    "Y_joint": self.positions["Y_joint"] + 0.12,
                    "Z_joint": self.positions["Z_joint"] + 0.08,
                },
            }
            lower_configurations = {
                station: {
                    **configuration,
                    "Y_joint": self.positions["Y_joint"] + 0.32,
                    "Z_joint": self.positions["Z_joint"] + 0.20,
                }
                for station, configuration in approach_configurations.items()
            }
            candidates = [*approach_configurations.values(), *lower_configurations.values()]
            if any(
                not limits[name][0] <= configuration[name] <= limits[name][1]
                for configuration in candidates
                for name in _ARM_JOINTS
            ):
                continue

            poses = {
                station: {
                    "approach": self._fk_for_joints(approach_configurations[station]),
                    "lower": self._fk_for_joints(lower_configurations[station]),
                }
                for station in ("A", "B")
            }
            vertical_drops = {
                station: poses[station]["approach"].position.z - poses[station]["lower"].position.z
                for station in ("A", "B")
            }
            separation = math.hypot(
                poses["A"]["lower"].position.x - poses["B"]["lower"].position.x,
                poses["A"]["lower"].position.y - poses["B"]["lower"].position.y,
            )
            if min(vertical_drops.values()) < 0.06 or separation < 0.16:
                continue

            targets = {
                station: {
                    "approach": approach_configurations[station],
                    "lower": lower_configurations[station],
                }
                for station in ("A", "B")
            }
            centers = {
                station: self._workpiece_center(poses[station]["lower"]) for station in ("A", "B")
            }
            self.node.get_logger().info(
                f"Selected stations by FK from active URDF-limited joint targets: "
                f"separation {separation:.3f} m, approach drop "
                f"{min(vertical_drops.values()):.3f} m"
            )
            return targets, poses, centers
        raise RuntimeError(
            "No station pair within active URDF joint limits produced a clear, separated FK workspace"
        )

    def run(self) -> None:
        wait_until(
            self.node,
            lambda: bool(self.description) and all(name in self.positions for name in _ARM_JOINTS),
            "Timed out waiting for robot description and production joint-state feedback",
        )
        self._wait_for_controllers()
        if not self.move_group.wait_for_server(timeout_sec=_TIMEOUT):
            raise RuntimeError("MoveIt MoveGroup action is unavailable")
        for client, name in (
            (self.apply_scene, "/apply_planning_scene"),
            (self.get_scene, "/get_planning_scene"),
            (self.compute_fk, "/compute_fk"),
        ):
            self._service_ready(client, name)
        if self.node.declare_parameter("wait_for_rviz", False).value is True:
            wait_until(
                self.node,
                lambda: self.node.count_subscribers("/monitored_planning_scene") > 0,
                "RViz did not subscribe to the MoveIt planning scene",
            )

        initial = self._fk()
        self.node.get_logger().info(
            f"Measured initial end-effector pose: ({initial.position.x:.3f}, "
            f"{initial.position.y:.3f}, {initial.position.z:.3f}) m"
        )
        targets, poses, centers = self._build_stations()
        table_tops = self._apply_workcell(centers)
        separation = math.hypot(
            centers["A"].position.x - centers["B"].position.x,
            centers["A"].position.y - centers["B"].position.y,
        )
        self.node.get_logger().info(
            f"Workcell support heights {table_tops['A']:.3f}/{table_tops['B']:.3f} m; "
            f"station separation {separation:.3f} m; gripper actuation is unavailable, "
            "so grasp/release are logical MoveIt attachment operations"
        )

        source = "A"
        cycle = 0
        while rclpy.ok():
            destination = "B" if source == "A" else "A"
            self._move_joints(
                targets[source]["approach"], poses[source]["approach"], f"approach station {source}"
            )
            self._set_acm_touch(True, source)
            self._move_joints(
                targets[source]["lower"], poses[source]["lower"], f"descend at station {source}"
            )
            self._attach()
            self._move_joints(
                targets[source]["approach"],
                poses[source]["approach"],
                f"lift from station {source}",
            )
            # Permit only the support contact at the pickup station while the
            # attached workpiece is lifted. Remove that exception before
            # planning the transfer so the rest of the workcell stays checked.
            self._set_acm_touch(False)
            self._move_joints(
                targets[destination]["approach"],
                poses[destination]["approach"],
                f"transfer to station {destination}",
            )
            self._set_acm_touch(True, destination)
            self._move_joints(
                targets[destination]["lower"],
                poses[destination]["lower"],
                f"descend at station {destination}",
            )
            self._detach(destination, centers[destination])
            self._move_joints(
                targets[destination]["approach"],
                poses[destination]["approach"],
                f"retract from station {destination}",
            )
            self._set_acm_touch(False)

            cycle += 1
            self.node.get_logger().info(
                f"Pick-and-place cycle {cycle} passed: {source} -> {destination} -> clear; "
                f"encoder-derived workpiece release verified at ({centers[destination].position.x:.3f}, "
                f"{centers[destination].position.y:.3f}, {centers[destination].position.z:.3f}) m"
            )
            source = destination


def main() -> int:
    rclpy.init()
    node = Node("arctos_pick_and_place")
    try:
        PickAndPlace(node).run()
        return 0
    except ExternalShutdownException, KeyboardInterrupt:
        return 0
    except (RuntimeError, ValueError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
