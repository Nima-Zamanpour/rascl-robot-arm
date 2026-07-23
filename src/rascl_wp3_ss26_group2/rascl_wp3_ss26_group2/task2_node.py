"""Task 2: solve and execute one runtime cube pose at a time."""

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .controller import ArmController
from .kinematics import ARM_JOINTS, RobotKinematics
from .task_common import joint_values, parameter_path, spin_node
from .trajectory import minimum_jerk_segment


class Task2Node(Node):
    def __init__(self):
        super().__init__('wp3_tsk2')
        urdf = parameter_path(self, 'urdf_path', '')
        self.kinematics = RobotKinematics(urdf)
        self.goal = np.array([
            float(self.declare_parameter('goal_x', 0.30).value),
            float(self.declare_parameter('goal_y', 0.0).value),
            float(self.declare_parameter('goal_z', 0.20).value),
        ])
        self.duration = float(self.declare_parameter('motion_duration', 2.0).value)
        self.gripper_action_duration = float(self.declare_parameter(
            'gripper_action_duration', 1.0
        ).value)
        self.gripper_close_delta = float(self.declare_parameter(
            'gripper_close_delta', 0.5
        ).value)
        self.minimum_radius = float(self.declare_parameter('minimum_feasible_radius', 0.0).value)
        self.maximum_radius = float(self.declare_parameter('maximum_feasible_radius', 0.30).value)
        self.minimum_shoulder_angle = float(self.declare_parameter(
            'minimum_shoulder_angle', -0.5 * np.pi
        ).value)
        self.maximum_shoulder_angle = float(self.declare_parameter(
            'maximum_shoulder_angle', 0.5 * np.pi
        ).value)
        self.action_name = str(self.declare_parameter(
            'trajectory_action', '/rascl_arm_controller/follow_joint_trajectory'
        ).value)
        self.controller = ArmController(self, self.action_name)
        # NOTE: bounds check disabled for testing — any IK-reachable point accepted
        self.current = np.zeros(3)
        self.current_gripper = 0.0
        self.state_initialized = False
        self.busy = False
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)
        self.create_subscription(Point, '/goal_poses', self._cube_pose, 10)

    def _joint_state(self, message: JointState):
        values = joint_values(message, ARM_JOINTS)
        if values is not None:
            self.current = np.asarray(values, dtype=float)
        gripper_values = joint_values(message, ('gripper_shaft_joint',))
        if gripper_values is not None:
            self.current_gripper = gripper_values[0]
        if values is not None and gripper_values is not None:
            self.state_initialized = True

    def _cube_pose(self, message: Point):
        if not self.state_initialized:
            self.get_logger().info('Ignoring goal: joint states not yet received', throttle_duration_sec=2.0)
            return
        if self.busy:
            self.get_logger().warning('Ignoring cube pose while another cube is active')
            return
        target = np.array([message.x, message.y, message.z], dtype=float)
        radius = float(np.linalg.norm(target[:2]))
        shoulder_angle = float(np.arctan2(target[1], target[0]))
        if not self.minimum_radius <= radius <= self.maximum_radius:
            self.get_logger().error(
                f'Cube radius {radius:.3f} is outside '
                f'[{self.minimum_radius:.3f}, {self.maximum_radius:.3f}]'
            )
            return
        if not self.minimum_shoulder_angle <= shoulder_angle <= self.maximum_shoulder_angle:
            self.get_logger().error(
                f'Cube shoulder angle {shoulder_angle:.3f} is outside the configured range'
            )
            return
        target_up = target + np.array([0.0, 0.0, 0.10])
        res_pick_up = self.kinematics.inverse_position(target_up, self.current)
        res_pick_down = self.kinematics.inverse_position(target, res_pick_up.joints if res_pick_up.success else self.current)
        
        if not (res_pick_up.success and res_pick_down.success):
            self.get_logger().error('No IK solution for pickup approach or grasp pose')
            return

        self.busy = True
        
        def pickup_up_done(succeeded):
            if not succeeded:
                self.busy = False
                return
            self.current = res_pick_up.joints
            pick_down_pts = minimum_jerk_segment(self.current, res_pick_down.joints, self.duration / 2.0)
            self.controller.send_arm_async(pick_down_pts, self.current_gripper, pickup_down_done)

        def pickup_down_done(succeeded):
            if not succeeded:
                self.busy = False
                return
            self.current = res_pick_down.joints

            def close_done(closed):
                if not closed:
                    self.get_logger().error('Gripper close trajectory failed')
                    self.busy = False
                    return
                closed_position = self.current_gripper + self.gripper_close_delta
                self.get_logger().info(
                    f'Gripper close complete: {self.current_gripper:.4f} -> '
                    f'{closed_position:.4f} rad')
                
                goal_target = self.goal
                goal_target_up = self.goal + np.array([0.0, 0.0, 0.10])
                
                res_place_up1 = self.kinematics.inverse_position(target_up, self.current)
                res_place_up2 = self.kinematics.inverse_position(goal_target_up, res_place_up1.joints)
                res_place_down = self.kinematics.inverse_position(goal_target, res_place_up2.joints)

                if not (res_place_up1.success and res_place_up2.success and res_place_down.success):
                    self.get_logger().error('No IK solution for place sequence')
                    self.busy = False
                    return

                def place_up1_done(succeeded):
                    if not succeeded:
                        self.busy = False
                        return
                    self.current = res_place_up1.joints
                    place_up2_pts = minimum_jerk_segment(self.current, res_place_up2.joints, self.duration)
                    self.controller.send_arm_async(place_up2_pts, closed_position, place_up2_done)
                    
                def place_up2_done(succeeded):
                    if not succeeded:
                        self.busy = False
                        return
                    self.current = res_place_up2.joints
                    place_down_pts = minimum_jerk_segment(self.current, res_place_down.joints, self.duration / 2.0)
                    self.controller.send_arm_async(place_down_pts, closed_position, place_down_done)

                def place_down_done(placed):
                    if not placed:
                        self.busy = False
                        return
                    self.current = res_place_down.joints

                    def open_done(opened):
                        if opened:
                            self.current_gripper = closed_position - self.gripper_close_delta
                            self.get_logger().info('Cube transferred to goal and gripper opened')
                        else:
                            self.get_logger().error('Gripper open trajectory failed')
                        self.busy = False

                    self.controller.send_gripper_async(
                        self.current,
                        closed_position,
                        closed_position - self.gripper_close_delta,
                        self.gripper_action_duration,
                        open_done,
                    )

                self.current_gripper = closed_position
                place_up1_pts = minimum_jerk_segment(self.current, res_place_up1.joints, self.duration / 2.0)
                self.controller.send_arm_async(place_up1_pts, closed_position, place_up1_done)

            self.get_logger().info(
                f'Closing gripper: {self.current_gripper:.4f} -> '
                f'{self.current_gripper + self.gripper_close_delta:.4f} rad')
            self.controller.send_gripper_async(
                self.current,
                self.current_gripper,
                self.current_gripper + self.gripper_close_delta,
                self.gripper_action_duration,
                close_done,
            )

        pick_up_pts = minimum_jerk_segment(self.current, res_pick_up.joints, self.duration)
        self.controller.send_arm_async(pick_up_pts, self.current_gripper, pickup_up_done)


def main(args=None):
    rclpy.init(args=args)
    spin_node(Task2Node())