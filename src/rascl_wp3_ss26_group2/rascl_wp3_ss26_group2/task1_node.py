"""Task 1: execute a precomputed trajectory file."""

import rclpy
from rclpy.node import Node

from .controller import ArmController
from .task_common import parameter_path, spin_node
from .trajectory import read_csv


class Task1Node(Node):
    def __init__(self):
        super().__init__('wp3_tsk1')
        self.trajectory_file = parameter_path(self, 'trajectory_file', 'data/task1_trajectory.csv')
        self.action_name = str(self.declare_parameter(
            'trajectory_action', '/rascl_arm_controller/follow_joint_trajectory'
        ).value)
        self.hold_seconds = float(self.declare_parameter('final_hold_seconds', 5.0).value)
        self.controller = ArmController(self, self.action_name)
        self.create_timer(0.1, self._start_once)
        self.started = False

    def _start_once(self):
        if self.started:
            return
        self.started = True
        try:
            names, points = read_csv(self.trajectory_file)
            if tuple(names) == ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint'):
                self.controller.send_arm_async(points, 0.0, self._trajectory_done)
            else:
                self.controller.send_async(names, points, self._trajectory_done)
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'Could not load task 1 trajectory: {exc}')
            self._finish()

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