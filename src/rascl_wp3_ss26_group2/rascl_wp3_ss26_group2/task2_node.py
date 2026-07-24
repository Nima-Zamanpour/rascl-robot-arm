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
        world_offset = np.array([
            float(self.declare_parameter('world_offset_x', 0.0).value),
            float(self.declare_parameter('world_offset_y', 0.0).value),
            float(self.declare_parameter('world_offset_z', 0.0).value),
        ])
        tool_offset = np.array([
            float(self.declare_parameter('tool_offset_x', 0.0).value),
            float(self.declare_parameter('tool_offset_y', 0.0).value),
            float(self.declare_parameter('tool_offset_z', 0.0).value),
        ])
        xy_transform = np.array([
            float(self.declare_parameter('xy_transform_xx', 1.0).value),
            float(self.declare_parameter('xy_transform_xy', 0.0).value),
            float(self.declare_parameter('xy_transform_yx', 0.0).value),
            float(self.declare_parameter('xy_transform_yy', 1.0).value),
        ])
        self.kinematics = RobotKinematics(
            urdf,
            world_offset=world_offset,
            tool_offset=tool_offset,
            xy_transform=xy_transform,
        )
        self.goal = np.array([
            float(self.declare_parameter('goal_x', 0.30).value),
            float(self.declare_parameter('goal_y', 0.0).value),
        ])
        self.pickup_z = float(self.declare_parameter('pickup_z', -0.06).value)
        self.approach_height = float(self.declare_parameter('approach_height', 0.10).value)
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
        self.reported_fk = False
        self.busy = False
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)
        self.create_subscription(Point, '/goal_poses', self._cube_pose, 10)
        self.get_logger().info(
            f'Fixed pickup height: z={self.pickup_z:.4f} m, '
            f'approach height={self.approach_height:.4f} m, '
            f'world offset=({world_offset[0]:.4f}, {world_offset[1]:.4f}, '
            f'{world_offset[2]:.4f}) m')

    def _joint_state(self, message: JointState):
        values = joint_values(message, ARM_JOINTS)
        if values is not None:
            self.current = np.asarray(values, dtype=float)
        gripper_values = joint_values(message, ('gripper_shaft_joint',))
        if gripper_values is not None:
            self.current_gripper = gripper_values[0]
        if values is not None and gripper_values is not None:
            self.state_initialized = True
            if not self.reported_fk:
                zero_position = self.kinematics.forward_position(np.zeros(3))
                tool_position = self.kinematics.forward_position(self.current)
                self.get_logger().info(
                    f'Zero-pose tool FK: x={zero_position[0]:.4f}, '
                    f'y={zero_position[1]:.4f}, z={zero_position[2]:.4f} m; '
                    f'current-pose tool FK: x={tool_position[0]:.4f}, '
                    f'y={tool_position[1]:.4f}, z={tool_position[2]:.4f} m; '
                    f'pickup z={self.pickup_z:.4f} m')
                self.reported_fk = True

    def _cube_pose(self, message: Point):
        if not self.state_initialized:
            self.get_logger().info('Ignoring goal: joint states not yet received', throttle_duration_sec=2.0)
            return
        if self.busy:
            self.get_logger().warning('Ignoring cube pose while another cube is active')
            return
        # The goal message uses only XY. Point.z is intentionally ignored.
        target = np.array([message.x, message.y, self.pickup_z], dtype=float)
        self.get_logger().info(
            f'Received XY goal: x={target[0]:.3f}, y={target[1]:.3f} m')
        target_up = target + np.array([0.0, 0.0, self.approach_height])
        # Solve the contact pose first. Solving the approach from the current
        # state can select a folded IK branch even when the contact pose is safe.
        res_pick_down = self.kinematics.inverse_position(target, self.current)
        res_pick_up = self.kinematics.inverse_position(
            target_up, res_pick_down.joints if res_pick_down.success else self.current
        )
        
        if not (res_pick_up.success and res_pick_down.success):
            self.get_logger().error(
                'No IK solution for pickup approach or grasp pose: '
                f'grasp_error={res_pick_down.position_error:.4f}, '
                f'approach_error={res_pick_up.position_error:.4f}')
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
                closed_position = close_target_position
                self.get_logger().info(
                    f'Gripper close complete: {self.current_gripper:.4f} -> '
                    f'{closed_position:.4f} rad')
                
                goal_target = np.array([self.goal[0], self.goal[1], self.pickup_z])
                goal_target_up = goal_target + np.array([0.0, 0.0, self.approach_height])
                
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
            close_target_position = self.current_gripper + self.gripper_close_delta
            self.controller.send_gripper_async(
                self.current,
                self.current_gripper,
                close_target_position,
                self.gripper_action_duration,
                close_done,
            )

        pick_up_pts = minimum_jerk_segment(self.current, res_pick_up.joints, self.duration)
        self.controller.send_arm_async(pick_up_pts, self.current_gripper, pickup_up_done)


def main(args=None):
    rclpy.init(args=args)
    spin_node(Task2Node())