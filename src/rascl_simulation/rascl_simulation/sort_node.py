"""Sort the cubes on the plate: the procedure from sorting.py on the ROS controller."""

import math

import numpy as np
import rclpy
from rascl_vision import plate
from rascl_vision.detector import Cube
from rascl_wp3_ss26_group2.controller import ArmController
from rascl_wp3_ss26_group2.task_common import joint_values, spin_node
from rascl_wp3_ss26_group2.trajectory import TrajectoryPoint, minimum_jerk_segment
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from .physics import ARM_JOINTS
from .sorting import GOALS, Look, Move, Sorter, start_joints

JOINTS = (*ARM_JOINTS, 'gripper_shaft_joint')
GRIPPER_STROKE = 1300.0         # rad, more than the gripper can close
READY_FROM_CLOSED = 800.0       # rad, see wp3.yaml
INIT_LIFT = 0.24                # rad, away from the plate before the gripper moves
MIN_CLOSING = 400.0             # rad, the gripper moves about 800 to its closed stop
SETTLE = 0.4                    # seconds between stopping and taking a picture
QUEUE = 10                      # joint states that may wait to be read
SILENCE = 1.0                   # seconds without joint states before subscribing again
MAX_SILENCES = 10
COLOURS = {'blue': (0.15, 0.49, 0.88), 'orange': (0.96, 0.45, 0.19), 'green': (0.0, 0.72, 0.58)}


class SortNode(Node):
    def __init__(self):
        super().__init__('sort_cubes')
        names = {colour: str(self.declare_parameter(f'goal_{colour}', square).value)
                 for colour, square in GOALS.items()}
        self.goals = {colour: plate.square_centre(name) for colour, name in names.items()}
        self.controller = ArmController(self, str(self.declare_parameter(
            'trajectory_action', '/rascl_arm_controller/follow_joint_trajectory').value))
        self.position = None            # measured motor angles
        self.gripper_ready = 0.0        # motor angle of the ready opening
        self.old_states = None          # waiting: joint states to skip after a movement
        self.heard = False              # joint states arrived since the last check
        self.silences = 0
        self.picture_after = None       # waiting for a picture taken after this time
        self.procedure = None
        self.goal_markers = self.create_publisher(
            MarkerArray, 'goals', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._subscribe()
        self.create_timer(SILENCE, self._check_joint_states)
        self.create_subscription(Detection3DArray, 'cube_detections', self._detections, 10)
        self._draw_goals()

    # --- results that let the procedure continue ----------------------------------

    def _joint_state(self, message: JointState):
        values = joint_values(message, JOINTS)
        if values is None:
            return
        self.position = np.array(values)
        self.heard, self.silences = True, 0
        if self.procedure is None:
            self.procedure = self._run()
            self._advance(None)
        elif self.old_states is not None:
            self.old_states -= 1
            if self.old_states < 0:
                self.old_states = None
                self._advance(float(self.position[3]) - self.gripper_ready)

    def _subscribe(self):
        self.joint_states = self.create_subscription(
            JointState, '/joint_states', self._joint_state, QUEUE)

    def _check_joint_states(self):
        """Subscribe again if the joint states stop, so that no old position is used."""
        if self.heard or self.procedure is None:
            self.heard = False
            return
        self.silences += 1
        if self.silences > MAX_SILENCES:
            self.get_logger().error('No joint states, giving up')
            raise SystemExit(1)
        self.get_logger().warning('No joint states, subscribing again')
        self.destroy_subscription(self.joint_states)
        self._subscribe()

    def _detections(self, message: Detection3DArray):
        if self.picture_after is None or Time.from_msg(message.header.stamp) < self.picture_after:
            return
        self.picture_after = None
        cubes = []
        for detection in message.detections:
            best = detection.results[0]
            pose = best.pose.pose
            cubes.append(Cube(
                best.hypothesis.class_id, pose.position.x, pose.position.y,
                2.0 * math.atan2(pose.orientation.z, pose.orientation.w), best.hypothesis.score))
        self._advance(cubes)

    def _advance(self, answer):
        """Run the procedure up to its next movement or picture."""
        try:
            step = self.procedure.send(answer)
        except StopIteration:
            raise SystemExit from None
        if isinstance(step, Look):
            self.picture_after = self.get_clock().now() + Duration(seconds=SETTLE)
            return
        offset = np.array([0.0, 0.0, 0.0, self.gripper_ready])
        points = [TrajectoryPoint(p.time, p.positions + offset, p.velocities, p.accelerations)
                  for p in step.points]
        self.get_logger().info(step.label)
        self.controller.send_async(JOINTS, points, lambda ok: self._moved(ok, step.label))

    def _moved(self, succeeded, label):
        if not succeeded:
            self.get_logger().error(f'Movement failed: {label}')
            raise SystemExit(1)
        # The queue may still hold positions from before the end of the movement.
        self.old_states = QUEUE

    # --- the procedure --------------------------------------------------------------

    def _run(self):
        # The gripper has no absolute position: close it until it stalls at the stop.
        start = self.position.copy()
        lifted = start - [0.0, INIT_LIFT, 0.0, 0.0]
        closed = lifted + [0.0, 0.0, 0.0, GRIPPER_STROKE]
        yield Move(minimum_jerk_segment(start, lifted, 3.0), 'lift')
        stalled = yield Move(minimum_jerk_segment(lifted, closed, 5.0), 'find the closed end stop')
        if stalled - start[3] < MIN_CLOSING:
            self.get_logger().error(
                f'The gripper did not close: it moved only {stalled - start[3]:.1f} rad')
            raise SystemExit(1)
        self.gripper_ready = stalled - READY_FROM_CLOSED
        self.get_logger().info(f'closed end stop at {stalled:.1f} rad')
        lifted[3] = stalled - self.gripper_ready
        yield Move(minimum_jerk_segment(
            lifted, np.append(start_joints(), 0.0), 4.0), 'open and go to the first view')

        sorter = Sorter(self.goals, self.get_logger().info)
        seen = yield from sorter.run()
        placed = 0
        for colour, goal in self.goals.items():
            if colour in seen:
                error = 1000.0 * math.hypot(seen[colour].x - goal[0], seen[colour].y - goal[1])
                placed += error < 10.0
                self.get_logger().info(f'{colour}: {error:.1f} mm from its goal, by camera')
        self.get_logger().info(
            f'Sorting completed: {placed} of {len(self.goals)} cubes at their goals, '
            f'{sorter.nudges} nudges')

    def _draw_goals(self):
        markers = MarkerArray()
        for index, (colour, goal) in enumerate(self.goals.items()):
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.ns, marker.id, marker.type = 'goals', index, Marker.CUBE
            marker.pose.position.x, marker.pose.position.y = map(float, goal)
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = 0.052
            marker.scale.z = 0.002
            marker.color.r, marker.color.g, marker.color.b = COLOURS[colour]
            marker.color.a = 1.0
            markers.markers.append(marker)
        self.goal_markers.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    spin_node(SortNode())
