"""ROS action adapter for the existing JointTrajectoryController."""

from typing import Iterable

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

from .kinematics import ARM_JOINTS, GRIPPER_JOINT
from .trajectory import TrajectoryPoint, minimum_jerk_segment


class ArmController:
    def __init__(self, node, action_name: str):
        self.node = node
        self.client = ActionClient(node, FollowJointTrajectory, action_name)

    def _goal(self, joint_names: Iterable[str], points: Iterable[TrajectoryPoint]):
        names = list(joint_names)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        for point in points:
            message = JointTrajectoryPoint()
            message.positions = point.positions.tolist()
            message.velocities = point.velocities.tolist()
            message.time_from_start.sec = int(point.time)
            message.time_from_start.nanosec = int((point.time % 1.0) * 1e9)
            goal.trajectory.points.append(message)

        return goal

    def send_async(
        self,
        joint_names: Iterable[str],
        points: Iterable[TrajectoryPoint],
        done_callback,
        timeout: float = 5.0,
    ) -> None:
        """Send a goal without spinning a second executor inside a callback."""
        if not self.client.wait_for_server(timeout_sec=timeout):
            self.node.get_logger().error('Trajectory action server is unavailable')
            done_callback(False)
            return

        send_future = self.client.send_goal_async(self._goal(joint_names, points))

        def goal_done(future):
            try:
                handle = future.result()
                if handle is None or not handle.accepted:
                    self.node.get_logger().error('Trajectory goal was rejected')
                    done_callback(False)
                    return
                result_future = handle.get_result_async()
                result_future.add_done_callback(result_done)
            except Exception as exc:  # pragma: no cover - ROS middleware failure
                self.node.get_logger().error(f'Trajectory goal failed: {exc}')
                done_callback(False)

        def result_done(future):
            try:
                result = future.result()
                succeeded = result is not None and result.result.error_code == 0
                if not succeeded and result is not None:
                    self.node.get_logger().error(
                        f'Trajectory controller returned error code '
                        f'{result.result.error_code}: {result.result.error_string}'
                    )
                done_callback(succeeded)
            except Exception as exc:  # pragma: no cover - ROS middleware failure
                self.node.get_logger().error(f'Trajectory result failed: {exc}')
                done_callback(False)

        send_future.add_done_callback(goal_done)

    def send(self, joint_names: Iterable[str], points: Iterable[TrajectoryPoint], timeout: float = 5.0) -> bool:
        """Deprecated synchronous wrapper for use outside a spinning callback."""
        if not self.client.wait_for_server(timeout_sec=timeout):
            self.node.get_logger().error('Trajectory action server is unavailable')
            return False
        future = self.client.send_goal_async(self._goal(joint_names, points))
        while not future.done():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        handle = future.result()
        if handle is None or not handle.accepted:
            return False
        result_future = handle.get_result_async()
        while not result_future.done():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        result = result_future.result()
        return result is not None and result.result.error_code == 0

    def send_arm(
        self,
        points: Iterable[TrajectoryPoint],
        gripper_position: float = 0.0,
        timeout: float = 5.0,
    ) -> bool:
        """Send an arm trajectory while holding the gripper actuator position."""
        arm_points = list(points)
        full_points = []
        for point in arm_points:
            full_points.append(TrajectoryPoint(
                point.time,
                positions=np.append(point.positions, gripper_position),
                velocities=np.append(point.velocities, 0.0),
                accelerations=np.append(point.accelerations, 0.0),
            ))
        return self.send((*ARM_JOINTS, GRIPPER_JOINT), full_points, timeout)

    def send_arm_async(self, points, gripper_position, done_callback, timeout: float = 5.0):
        arm_points = list(points)
        full_points = [TrajectoryPoint(
            point.time,
            positions=np.append(point.positions, gripper_position),
            velocities=np.append(point.velocities, 0.0),
            accelerations=np.append(point.accelerations, 0.0),
        ) for point in arm_points]
        self.send_async((*ARM_JOINTS, GRIPPER_JOINT), full_points, done_callback, timeout)

    def send_gripper_async(
        self,
        arm_position,
        start_position: float,
        goal_position: float,
        duration: float,
        done_callback,
        timeout: float = 5.0,
    ) -> None:
        """Move only the shaft while holding the arm at its current pose."""
        arm_values = np.asarray(tuple(arm_position), dtype=float)
        if arm_values.shape != (len(ARM_JOINTS),):
            raise ValueError('arm_position must contain three joint values')
        shaft_points = minimum_jerk_segment([start_position], [goal_position], duration)
        full_points = [TrajectoryPoint(
            point.time,
            positions=np.append(arm_values, point.positions[0]),
            velocities=np.append(np.zeros(len(ARM_JOINTS)), point.velocities[0]),
            accelerations=np.append(np.zeros(len(ARM_JOINTS)), point.accelerations[0]),
        ) for point in shaft_points]
        self.send_async((*ARM_JOINTS, GRIPPER_JOINT), full_points, done_callback, timeout)
