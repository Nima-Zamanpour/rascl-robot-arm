#!/usr/bin/env python3
"""Terminal jog tool for the RASCL arm — for calibration point collection.

Usage (inside the container, robot launched):
    python3 /root/ws/tools/jog.py

Commands at the prompt:
    1 0.05      move joint 1 (shoulder) by +0.05 rad
    2 -0.02     move joint 2 (upperarm) by -0.02 rad
    3 0.1       move joint 3 (lowerarm) by +0.1 rad
    g Q1 Q2 Q3  go to absolute arm position (slow)
    c 200       move gripper shaft by +200 rad (close); c -200 opens
    z           go to zero pose (slow)
    s           show current /joint_states and the last commanded target
    r           record: print current state as a calibration CSV line
    q           quit

Per-step delta is clamped to MAX_STEP. Targets are clamped to LIMITS.
The gripper shaft is held at its position measured on startup.
"""

import sys

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')
GRIPPER_JOINT = 'gripper_shaft_joint'
ACTION = '/rascl_arm_controller/follow_joint_trajectory'
CSV_PATH = '/root/ws/calib_points.csv'

MAX_STEP = 0.15          # rad, per jog command
SLOW_SPEED = 0.25        # rad/s for absolute moves (g / z)
JOG_DURATION = 1.5       # s, per jog step
# Conservative limits (URDF values, tighter than rascl_calibration.txt).
LIMITS = ((-1.560, 1.576), (-1.168, 1.152), (-1.144, 1.128))


class Jog(Node):
    def __init__(self):
        super().__init__('rascl_jog')
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)
        self.measured = None
        self.gripper = 0.0
        self.create_subscription(JointState, '/joint_states', self._cb, 10)

    def _cb(self, msg):
        try:
            arm = [msg.position[msg.name.index(j)] for j in ARM_JOINTS]
            self.gripper = msg.position[msg.name.index(GRIPPER_JOINT)]
            self.measured = arm
        except ValueError:
            pass

    def refresh(self, seconds=0.5):
        import time
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, target, duration, gripper=None):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(ARM_JOINTS) + [GRIPPER_JOINT]
        pt = JointTrajectoryPoint()
        grip = self.gripper if gripper is None else gripper
        pt.positions = [float(v) for v in target] + [float(grip)]
        pt.time_from_start.sec = int(duration)
        pt.time_from_start.nanosec = int((duration % 1.0) * 1e9)
        goal.trajectory.points.append(pt)

        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            print('  !! goal rejected')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result()
        ok = result is not None and result.result.error_code == 0
        if not ok:
            print(f'  !! controller error: '
                  f'{result.result.error_code if result else "no result"} '
                  f'{result.result.error_string if result else ""}')
        return ok


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def main():
    rclpy.init()
    node = Jog()
    print('waiting for action server and /joint_states ...')
    if not node.client.wait_for_server(timeout_sec=10.0):
        print('action server not available — is the robot launched?')
        sys.exit(1)
    while node.measured is None:
        rclpy.spin_once(node, timeout_sec=0.2)

    target = list(node.measured)
    print(f'start:   q = {[round(v, 4) for v in node.measured]}  '
          f'gripper = {node.gripper:.4f}')
    print(__doc__.split('Commands at the prompt:')[1])

    while True:
        try:
            line = input('jog> ').strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()

        if cmd == 'q':
            break
        elif cmd == 's':
            node.refresh()
            print(f'  measured : {[round(v, 4) for v in node.measured]}')
            print(f'  target   : {[round(v, 4) for v in target]}')
            print(f'  gripper  : measured {node.gripper:.1f} rad')
        elif cmd == 'r':
            node.refresh()
            q = node.measured
            if len(parts) == 3:
                x_mm, y_mm = parts[1], parts[2]
            else:
                x_mm = input('  square X (mm): ').strip()
                y_mm = input('  square Y (mm): ').strip()
            row = f'{q[0]:.4f},{q[1]:.4f},{q[2]:.4f},{x_mm},{y_mm}'
            with open(CSV_PATH, 'a') as stream:
                stream.write(row + '\n')
            print(f'  saved to {CSV_PATH}: {row}')
        elif cmd == 'z' or cmd == 'g':
            if cmd == 'z':
                dest = [0.0, 0.0, 0.0]
            else:
                if len(parts) != 4:
                    print('  usage: g Q1 Q2 Q3')
                    continue
                try:
                    dest = [float(v) for v in parts[1:4]]
                except ValueError:
                    print('  usage: g Q1 Q2 Q3 (numbers)')
                    continue
            dest = [clamp(v, *LIMITS[i]) for i, v in enumerate(dest)]
            node.refresh()
            dist = max(abs(d - c) for d, c in zip(dest, node.measured))
            duration = max(2.0, dist / SLOW_SPEED)
            print(f'  moving to {dest} over {duration:.1f}s ...')
            if node.send(dest, duration):
                target = list(dest)
                print('  done')
        elif cmd == 'c':
            if len(parts) != 2:
                print('  usage: c <delta_rad>  (e.g. c 200 to close, c -200 to open)')
                continue
            try:
                delta = float(parts[1])
            except ValueError:
                print('  delta must be a number')
                continue
            node.refresh()
            grip_target = node.gripper + delta
            duration = max(2.0, abs(delta) / 80.0)
            print(f'  gripper {node.gripper:+.1f} -> {grip_target:+.1f} rad '
                  f'over {duration:.1f}s ...')
            if node.send(target, duration, gripper=grip_target):
                print('  done')
        elif cmd in ('1', '2', '3'):
            if len(parts) != 2:
                print('  usage: <joint 1|2|3> <delta_rad>')
                continue
            try:
                delta = float(parts[1])
            except ValueError:
                print('  delta must be a number')
                continue
            if abs(delta) > MAX_STEP:
                print(f'  |delta| capped at {MAX_STEP} rad')
                delta = MAX_STEP if delta > 0 else -MAX_STEP
            idx = int(cmd) - 1
            new = list(target)
            new[idx] = clamp(new[idx] + delta, *LIMITS[idx])
            if node.send(new, JOG_DURATION):
                target = new
        else:
            print('  commands: 1|2|3 <delta>, g Q1 Q2 Q3, z, s, r, q')

    node.destroy_node()
    rclpy.shutdown()
    print('bye')


if __name__ == '__main__':
    main()
