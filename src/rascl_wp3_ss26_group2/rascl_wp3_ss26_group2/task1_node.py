"""Task 1: execute a precomputed offline trajectory file.

The trajectory CSV is generated offline by tools/generate_task1.py. Its
gripper column is RELATIVE to the ready opening (0 = ready/open, positive
closes): the claw encoder zero is arbitrary at every power-on, so the node
first references the claw against the closed end stop (same procedure as
task 2) and shifts the whole column by the resulting ready position.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .controller import ArmController
from .task_common import joint_values, parameter_path, spin_node
from .trajectory import minimum_jerk_segment, read_csv

ARM_JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')
GRIPPER_JOINT = 'gripper_shaft_joint'
EXPECTED_JOINTS = ARM_JOINTS + (GRIPPER_JOINT,)
UPPERARM_LIMITS = (-1.168, 1.152)


class Task1Node(Node):
    def __init__(self):
        super().__init__('wp3_tsk1')
        self.trajectory_file = parameter_path(self, 'trajectory_file', 'data/task1_trajectory.csv')
        self.action_name = str(self.declare_parameter(
            'trajectory_action', '/rascl_arm_controller/follow_joint_trajectory'
        ).value)
        self.hold_seconds = float(self.declare_parameter('final_hold_seconds', 5.0).value)
        # Same claw-referencing parameters as task 2 (see wp3.yaml comments).
        self.gripper_action_duration = float(self.declare_parameter(
            'gripper_action_duration', 2.0).value)
        self.gripper_close_delta = float(self.declare_parameter(
            'gripper_close_delta', 420.0).value)
        self.gripper_full_stroke = float(self.declare_parameter(
            'gripper_full_stroke', 1300.0).value)
        self.gripper_ready_from_closed = float(self.declare_parameter(
            'gripper_ready_from_closed', 800.0).value)
        # Raise the upperarm this much before the claw sweep so the claw
        # cannot scrape the plate at the homed posture.
        self.init_lift = float(self.declare_parameter('init_lift', 0.24).value)

        self.controller = ArmController(self, self.action_name)
        self.current = None
        self.current_gripper = 0.0
        self.started = False
        self.create_subscription(JointState, '/joint_states', self._joint_state, 10)

    def _joint_state(self, message: JointState):
        values = joint_values(message, ARM_JOINTS)
        if values is not None:
            self.current = np.asarray(values, dtype=float)
        gripper_values = joint_values(message, (GRIPPER_JOINT,))
        if gripper_values is not None:
            self.current_gripper = gripper_values[0]
        if not self.started and values is not None and gripper_values is not None:
            self.started = True
            self._lift_for_init()

    def _lift_for_init(self):
        lifted = self.current.copy()
        lifted[1] = float(np.clip(lifted[1] - self.init_lift, *UPPERARM_LIMITS))

        def lift_done(ok):
            if not ok:
                self.get_logger().error('Init lift failed')
                return self._finish()
            self.current = lifted
            self._reference_gripper()

        self.get_logger().info('Task 1 init: lifting away from the plate')
        self.controller.send_arm_async(
            minimum_jerk_segment(self.current, lifted, 4.0),
            self.current_gripper, lift_done)

    def _reference_gripper(self):
        start = self.current_gripper
        sweep_target = start + self.gripper_full_stroke
        sweep_duration = self.gripper_action_duration * (
            self.gripper_full_stroke / self.gripper_close_delta)
        self.get_logger().info(
            f'Task 1 init: referencing claw against the closed end stop '
            f'({start:.1f} -> {sweep_target:.1f} rad over {sweep_duration:.1f} s)')

        def closed_done(ok):
            if not ok:
                self.get_logger().info('Close sweep stalled at the end stop (expected)')
            closed_end = self.current_gripper
            ready = closed_end - self.gripper_ready_from_closed
            self.get_logger().info(
                f'Task 1 init: closed end at {closed_end:.1f} rad, ready '
                f'opening at {ready:.1f} rad')
            self.controller.send_gripper_async(
                self.current, closed_end, ready,
                self.gripper_action_duration * (
                    self.gripper_ready_from_closed / self.gripper_close_delta),
                lambda ok2: self._execute(ready) if ok2 else self._fail_init())

        self.controller.send_gripper_async(
            self.current, start, sweep_target, sweep_duration, closed_done)

    def _fail_init(self):
        self.get_logger().error('Gripper referencing failed')
        self._finish()

    def _execute(self, gripper_ready: float):
        try:
            names, points = read_csv(self.trajectory_file)
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'Could not load task 1 trajectory: {exc}')
            return self._finish()
        if tuple(names) != EXPECTED_JOINTS:
            self.get_logger().error(
                f'Trajectory joints {names} != expected {EXPECTED_JOINTS}; '
                f'regenerate with tools/generate_task1.py')
            return self._finish()
        # The CSV gripper column is relative to the ready opening.
        for point in points:
            point.positions[-1] += gripper_ready

        first_arm = np.asarray(points[0].positions[:3], dtype=float)

        def bridge_done(ok):
            if not ok:
                self.get_logger().error('Bridge to the trajectory start failed')
                return self._finish()
            self.current = first_arm
            self.get_logger().info(
                f'Executing offline trajectory ({len(points)} points, '
                f'{points[-1].time:.1f} s)')
            self.controller.send_async(list(EXPECTED_JOINTS), points, self._trajectory_done)

        # Move from wherever init left the arm to the trajectory's first
        # posture, so the offline file never has to know the homed pose.
        self.get_logger().info('Bridging to the trajectory start posture')
        self.controller.send_arm_async(
            minimum_jerk_segment(self.current, first_arm, 4.0),
            gripper_ready, bridge_done)

    def _trajectory_done(self, succeeded):
        if succeeded:
            self.get_logger().info(
                f'Task 1 trajectory completed; holding for {self.hold_seconds:.1f} seconds'
            )
            self.create_timer(self.hold_seconds, self._finish)
        else:
            self.get_logger().error('Task 1 trajectory failed')
            self._finish()

    def _finish(self):
        raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    spin_node(Task1Node())
