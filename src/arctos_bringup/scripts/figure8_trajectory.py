#!/usr/bin/env python3
"""Trace a figure 8 with X_joint (side to side) and Z_joint (up and down).

Run in simulation with RViz:
  make sim RVIZ=1 SCENARIO=figure8
  make sim BACKEND=can RVIZ=1 SCENARIO=figure8

The whole path is sent to arctos_controller as one FollowJointTrajectory goal.
With RViz the figure 8 repeats until Ctrl+C.
"""

import math
import time
from collections.abc import Callable

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

# joint names
joints = ["X_joint", "Y_joint", "Z_joint", "A_joint", "B_joint", "C_joint"]

# home
center = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# joint needed for the figure 8
side_joint = 0
updown_joint = 2

# How far each joint swings from center (radians)
side_joint_limit = 0.4
updown_joint_limit = 0.4

# Controls the figure 8
num_points = 50
loop_time = 8.0
loops = 2
start_time = 3.0  # seconds to settle at home before the first loop

_TIMEOUT = 30.0


# convert seconds to duration
def to_duration(seconds: float) -> Duration:
    d = Duration()
    d.sec = int(seconds)
    d.nanosec = int((seconds - d.sec) * 1e9)
    return d


# make point for arm to go to
def make_point(angles: list[float], seconds: float) -> JointTrajectoryPoint:
    p = JointTrajectoryPoint()
    p.positions = angles
    p.time_from_start = to_duration(seconds)
    return p


def build_trajectory() -> list[JointTrajectoryPoint]:
    points = [make_point(list(center), start_time)]  # adds the starting point (home)

    for loop in range(loops):  # number of loops
        for i in range(1, num_points + 1):  # number of points
            t = 2 * math.pi * i / num_points  # how far along the figure 8 the arm is
            angle = list(center)
            angle[side_joint] += side_joint_limit * math.sin(t)  # Traces the 8 from side
            angle[updown_joint] += updown_joint_limit * math.sin(2 * t)  # Traces the 8 up/down
            seconds = start_time + loop * loop_time + (i * loop_time / num_points)
            points.append(make_point(angle, seconds))  # adds each figure 8 point
    return points


def wait_until(node: Node, condition: Callable[[], bool], failure: str) -> None:
    deadline = time.monotonic() + _TIMEOUT
    while rclpy.ok() and time.monotonic() < deadline:
        if condition():
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError(failure)


# Node
class Figure8(Node):
    def __init__(self) -> None:
        super().__init__("figure8")
        self.client = ActionClient(
            self, FollowJointTrajectory, "/arctos_controller/follow_joint_trajectory"
        )
        self.controllers = self.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.wait_for_rviz = self.declare_parameter("wait_for_rviz", False).value is True
        self.repeat = self.declare_parameter("repeat_scenario", False).value is True

    def controllers_active(self) -> bool:
        future = self.controllers.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=_TIMEOUT)
        if future.result() is None:
            return False
        active = {c.name for c in future.result().controller if c.state == "active"}
        return {"joint_state_broadcaster", "arctos_controller"} <= active

    def wait_for_arm(self) -> None:
        self.get_logger().info("waiting for arm")
        if not self.controllers.wait_for_service(timeout_sec=_TIMEOUT):
            raise RuntimeError("Controller manager service is unavailable")
        wait_until(self, self.controllers_active, "The arm controller did not activate")
        if not self.client.wait_for_server(timeout_sec=_TIMEOUT):  # wait until the sim is running
            raise RuntimeError("Arm trajectory action is unavailable")
        if self.wait_for_rviz:  # so the motion does not finish before RViz shows it
            wait_until(
                self,
                lambda: self.count_subscribers("/monitored_planning_scene") > 0,
                "RViz did not subscribe to the MoveIt planning scene",
            )

    def run_once(self, cycle: int) -> None:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints  # which joints the angles are for
        goal.trajectory.points = build_trajectory()  # all the figure 8 points

        total = goal.trajectory.points[-1].time_from_start.sec  # how long the path will take
        self.get_logger().info(
            f"Sending trajectory with {len(goal.trajectory.points)} points, "
            f"total time: {total} seconds" + (f" (cycle {cycle})" if self.repeat else "")
        )

        send_future = self.client.send_goal_async(goal)  # send the goal to the controller
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=_TIMEOUT)
        goal_handle = send_future.result()  # did the controller take the job?
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Controller rejected the trajectory")

        result_future = goal_handle.get_result_async()  # ask for the final result
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=total + _TIMEOUT)
        response = result_future.result()
        if response is None:
            raise RuntimeError("Timed out waiting for the trajectory to finish")
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(
                f"Trajectory failed with error code: {response.result.error_code} "
                f"({response.result.error_string})"
            )
        self.get_logger().info("Figure 8 passed: trajectory completed successfully")

    def run(self) -> None:
        self.wait_for_arm()
        cycle = 1
        while rclpy.ok():
            self.run_once(cycle)
            if not self.repeat:
                break
            cycle += 1


def main() -> int:
    rclpy.init()  # start ROS2
    node = Figure8()  # make node
    try:
        node.run()  # do the figure 8
        return 0
    except ExternalShutdownException:
        return 0
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
