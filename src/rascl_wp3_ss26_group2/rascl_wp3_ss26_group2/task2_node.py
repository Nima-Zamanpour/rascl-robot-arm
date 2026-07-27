"""Task 2: solve and execute one runtime cube pose at a time.

Targeting uses the empirical polar calibration (see polar.py): azimuth from
the shoulder turntable, radius from a measured posture table, height inherited
from the calibration postures. The URDF is only used for small relative lifts.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .controller import ArmController
from .kinematics import ARM_JOINTS, RobotKinematics
from .polar import PolarPlane, lift_posture
from .task_common import joint_values, parameter_path, spin_node
from .trajectory import minimum_jerk_segment


class Task2Node(Node):
    def __init__(self):
        super().__init__('wp3_tsk2')
        urdf = parameter_path(self, 'urdf_path', '')
        # Raw URDF kinematics: used ONLY for relative lift jacobians.
        self.kinematics = RobotKinematics(urdf)
        self.polar = PolarPlane(
            origin_x=float(self.declare_parameter('polar_origin_x', 0.0).value),
            origin_y=float(self.declare_parameter('polar_origin_y', 0.0).value),
            azimuth_offset=float(self.declare_parameter('polar_azimuth_offset', 0.0).value),
            tangential=float(self.declare_parameter('polar_tangential', 0.0).value),
            table_radius=list(self.declare_parameter(
                'polar_table_radius', [0.18, 0.30]).value),
            table_q2=list(self.declare_parameter(
                'polar_table_q2', [0.65, 0.72]).value),
            table_q3=list(self.declare_parameter(
                'polar_table_q3', [-0.82, -0.05]).value),
        )
        self.goal = np.array([
            float(self.declare_parameter('goal_x', 0.30).value),
            float(self.declare_parameter('goal_y', 0.0).value),
        ])
        self.approach_height = float(self.declare_parameter('approach_height', 0.02).value)
        # All horizontal travel happens this far above the pickup plane; the
        # sequence always starts by lifting straight up from wherever the arm
        # is, so a start posture at plate height cannot sweep into the plate.
        self.travel_height = float(self.declare_parameter('travel_height', 0.06).value)
        self.duration = float(self.declare_parameter('motion_duration', 8.0).value)
        self.gripper_action_duration = float(self.declare_parameter(
            'gripper_action_duration', 2.0
        ).value)
        self.gripper_close_delta = float(self.declare_parameter(
            'gripper_close_delta', 200.0
        ).value)
        self.action_name = str(self.declare_parameter(
            'trajectory_action', '/rascl_arm_controller/follow_joint_trajectory'
        ).value)
        self.controller = ArmController(self, self.action_name)
        self.current = np.zeros(3)
        self.current_gripper = 0.0
        self.state_initialized = False
        self.reported_ready = False
        self.busy = False

        goal_solution = self.polar.solve(self.goal[0], self.goal[1])
        if goal_solution is None:
            self.get_logger().error(
                f'Drop-off goal ({self.goal[0]:.3f}, {self.goal[1]:.3f}) is outside '
                f'the calibrated annulus '
                f'[{self.polar.radius_min:.3f}, {self.polar.radius_max:.3f}] m!')
        else:
            self.get_logger().info(
                f'Drop-off goal ({self.goal[0]:.3f}, {self.goal[1]:.3f}) -> '
                f'q={np.round(goal_solution.joints, 4).tolist()}, '
                f'radius {goal_solution.radius:.3f} m')

        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)
        self.create_subscription(Point, '/goal_poses', self._cube_pose, 10)
        self.get_logger().info(
            f'Polar targeting ready: annulus '
            f'[{self.polar.radius_min:.3f}, {self.polar.radius_max:.3f}] m, '
            f'approach height {self.approach_height:.3f} m')

    def _joint_state(self, message: JointState):
        values = joint_values(message, ARM_JOINTS)
        if values is not None:
            self.current = np.asarray(values, dtype=float)
        gripper_values = joint_values(message, ('gripper_shaft_joint',))
        if gripper_values is not None:
            self.current_gripper = gripper_values[0]
        if values is not None and gripper_values is not None:
            if not self.state_initialized:
                self.state_initialized = True
            if not self.reported_ready:
                self.get_logger().info(
                    f'Joint states received: arm={np.round(self.current, 4).tolist()}, '
                    f'gripper={self.current_gripper:.2f} rad')
                self.reported_ready = True

    def _cube_pose(self, message: Point):
        if not self.state_initialized:
            self.get_logger().info(
                'Ignoring goal: joint states not yet received',
                throttle_duration_sec=2.0)
            return
        if self.busy:
            self.get_logger().warning('Ignoring cube pose while another cube is active')
            return
        # The goal message uses only XY. Point.z is intentionally ignored.
        pick = self.polar.solve(message.x, message.y)
        if pick is None:
            self.get_logger().error(
                f'Cube at ({message.x:.3f}, {message.y:.3f}) is outside the '
                f'calibrated annulus '
                f'[{self.polar.radius_min:.3f}, {self.polar.radius_max:.3f}] m '
                f'or the shoulder range')
            return
        place = self.polar.solve(self.goal[0], self.goal[1])
        if place is None:
            self.get_logger().error('Drop-off goal is not solvable; check goal_x/goal_y')
            return

        pick_down = pick.joints
        pick_travel = lift_posture(self.kinematics, pick_down, self.travel_height)
        place_down = place.joints
        place_travel = lift_posture(self.kinematics, place_down, self.travel_height)
        # Straight up from wherever the arm currently is, BEFORE any sideways
        # motion: joint-space interpolation between two plate-height postures
        # can dip into the plate halfway.
        start_lifted = lift_posture(self.kinematics, self.current, self.travel_height)

        self.get_logger().info(
            f'Cube ({message.x:.3f}, {message.y:.3f}): radius {pick.radius:.3f} m, '
            f'pick q={np.round(pick_down, 4).tolist()}')

        self.busy = True
        gripper_open = self.current_gripper

        def fail(step):
            def callback(succeeded=False):
                self.get_logger().error(f'Step failed: {step}')
                self.busy = False
            return callback

        def move(points_from, points_to, duration, gripper, next_step):
            segment = minimum_jerk_segment(points_from, points_to, duration)
            self.controller.send_arm_async(segment, gripper, next_step)

        def start_lift_done(ok):
            if not ok:
                return fail('initial lift away from the plate')()
            self.current = start_lifted
            move(start_lifted, pick_travel, self.duration, gripper_open, approach_done)

        def approach_done(ok):
            if not ok:
                return fail('travel above cube')()
            self.current = pick_travel
            move(pick_travel, pick_down, self.duration / 2.0, gripper_open, descend_done)

        def descend_done(ok):
            if not ok:
                return fail('descend to cube')()
            self.current = pick_down
            closed = gripper_open + self.gripper_close_delta
            self.get_logger().info(
                f'Closing gripper: {gripper_open:.1f} -> {closed:.1f} rad')
            self.controller.send_gripper_async(
                self.current, gripper_open, closed,
                self.gripper_action_duration, grasp_done)

        def grasp_done(ok):
            # A stall on the cube can abort the trajectory goal even though the
            # grasp itself succeeded; rely on the stall-grasp and continue.
            if not ok:
                self.get_logger().warning(
                    'Gripper close reported failure (expected on stall) - continuing')
            closed = gripper_open + self.gripper_close_delta
            self.current_gripper = closed
            move(pick_down, pick_travel, self.duration / 2.0, closed, lift_done)

        def lift_done(ok):
            if not ok:
                return fail('lift cube')()
            self.current = pick_travel
            closed = gripper_open + self.gripper_close_delta
            move(pick_travel, place_travel, self.duration, closed, transfer_done)

        def transfer_done(ok):
            if not ok:
                return fail('transfer to goal')()
            self.current = place_travel
            closed = gripper_open + self.gripper_close_delta
            move(place_travel, place_down, self.duration / 2.0, closed, place_done)

        def place_done(ok):
            if not ok:
                return fail('descend to goal')()
            self.current = place_down
            closed = gripper_open + self.gripper_close_delta
            self.controller.send_gripper_async(
                self.current, closed, gripper_open,
                self.gripper_action_duration, release_done)

        def release_done(ok):
            if not ok:
                self.get_logger().warning(
                    'Gripper open reported failure (expected on stall) - continuing')
            self.current_gripper = gripper_open
            move(place_down, place_travel, self.duration / 2.0, gripper_open, retreat_done)

        def retreat_done(ok):
            if ok:
                self.current = place_travel
                self.get_logger().info('Cube transferred to goal, ready for the next one')
            else:
                self.get_logger().error('Retreat from goal failed')
            self.busy = False

        move(self.current, start_lifted, self.duration / 2.0, gripper_open, start_lift_done)


def main(args=None):
    rclpy.init(args=args)
    spin_node(Task2Node())
