"""Stand in for the motor drives: MuJoCo physics behind the ROS controllers.

With ``camera`` enabled, the plate gets its index markers, and the picture from the
camera on the arm is published as well.

The joint_state_topic_hardware_interface plugin sends the controller's motor
commands here and reads the simulated motor positions back, so the controller
sees tracking errors and the gripper stalling on a cube. The node also publishes
the arm in the URDF convention and the cubes for RViz.
"""

import time

from geometry_msgs.msg import Point, TransformStamped
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from . import camera
from .arm_model import CUBE_SIZE, finger_joints
from .physics import ARM_JOINTS, CUBE_COLOURS, ArmSimulation

MOTOR_JOINTS = (*ARM_JOINTS, 'gripper_shaft_joint')
PERIOD = 0.01


class PhysicsNode(Node):
    def __init__(self):
        super().__init__('physics_sim')
        # The system time may be set back; timers that follow it would stop for that long.
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        # x, y (mm) and number of cubes for each starting stack.
        stacks = self.declare_parameter(
            'stacks', [-220.0, 120.0, 1.0, -30.0, 170.0, 2.0]).value
        layout = [(stacks[i] / 1000.0, stacks[i + 1] / 1000.0, int(stacks[i + 2]))
                  for i in range(0, len(stacks), 3)]
        self.camera = None
        if self.declare_parameter('camera', False).value:
            # Imported only here: the stacking demo does not need OpenCV.
            from .trial import printed_plate, random_layout
            layout = random_layout(int(self.declare_parameter('seed', 1).value))
            self.simulation = ArmSimulation(layout, plate=printed_plate())
            self._start_camera()
        else:
            self.simulation = ArmSimulation(layout)
        self.motors = self.create_publisher(JointState, 'robot_joint_states', 10)
        self.model = self.create_publisher(JointState, 'model_joint_states', 10)
        self.markers = self.create_publisher(MarkerArray, 'scene', 10)
        self.frames = TransformBroadcaster(self)
        self.create_subscription(JointState, 'robot_joint_commands', self._command, 10)
        self.ticks = 0
        self.last = time.monotonic()
        self.create_timer(PERIOD, self._tick, clock=self.steady)

    def _start_camera(self):
        self.camera = camera.ArmCamera(self.simulation)
        # Reliable: large pictures easily lose a part on the way otherwise.
        self.images = self.create_publisher(Image, 'camera/image_raw', 1)
        self.infos = self.create_publisher(CameraInfo, 'camera/camera_info', 10)
        self.info = CameraInfo()
        self.info.header.frame_id = 'camera_optical_frame'
        self.info.width, self.info.height = camera.WIDTH, camera.HEIGHT
        self.info.distortion_model = 'plumb_bob'
        self.info.d = [0.0] * 5
        self.info.k = camera.MATRIX.ravel().tolist()
        self.info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self.info.p = np.column_stack([camera.MATRIX, np.zeros(3)]).ravel().tolist()
        self.plate = self.create_publisher(Marker, 'plate', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.plate.publish(self._index_markers())
        rate = float(self.declare_parameter('camera_rate', 5.0).value)
        self.create_timer(1.0 / rate, self._take_picture, clock=self.steady)

    def _take_picture(self):
        picture = self.camera.image()
        self.info.header.stamp = self.get_clock().now().to_msg()
        message = Image()
        message.header = self.info.header
        message.height, message.width = picture.shape[:2]
        message.encoding, message.step = 'rgb8', 3 * picture.shape[1]
        message.data = picture.tobytes()
        self.infos.publish(self.info)
        self.images.publish(message)

    @staticmethod
    def _index_markers():
        """The black cells of all plate markers, as one shape for RViz."""
        from rascl_vision import plate
        shape = Marker()
        shape.header.frame_id = 'world'
        shape.ns, shape.type = 'plate', Marker.TRIANGLE_LIST
        shape.pose.orientation.w = 1.0
        shape.scale.x = shape.scale.y = shape.scale.z = 1.0
        shape.color.r = shape.color.g = shape.color.b = 0.1
        shape.color.a = 1.0
        cell = plate.MARKER / plate.CELLS
        for marker in range(plate.COLUMNS * plate.ROWS):
            left, top = plate.marker_centre(marker) + np.array([-0.5, 0.5]) * plate.MARKER
            for row, column in zip(*np.nonzero(plate.marker_cells(marker))):
                x, y = float(left + column * cell), float(top - row * cell)
                a, b, c, d = (Point(x=px, y=py, z=0.0) for px, py in (
                    (x, y - cell), (x + cell, y - cell), (x + cell, y), (x, y)))
                shape.points += [a, b, c, a, c, d]
        return shape

    def _command(self, message: JointState):
        values = dict(zip(message.name, message.position))
        for index, name in enumerate(MOTOR_JOINTS):
            value = values.get(name)
            if value is not None and value == value:  # skip NaN
                self.simulation.command[index] = value

    def _tick(self):
        now = time.monotonic()
        self.simulation.step(min(now - self.last, 0.1))
        self.last = now

        self._publish(self.motors, MOTOR_JOINTS, self.simulation.motor_positions)
        joints = dict(zip(ARM_JOINTS, self.simulation.model_joints))
        joints.update(finger_joints(self.simulation.opening))
        self._publish(self.model, joints.keys(), joints.values())
        self._publish_cube_frames()
        if self.ticks % 100 == 0:  # shapes only; the frames above move them
            self._draw()
        self.ticks += 1

    def _publish(self, publisher, names, positions):
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = list(names)
        state.position = [float(value) for value in positions]
        publisher.publish(state)

    def _publish_cube_frames(self):
        transforms = []
        for name in self.simulation.cubes:
            position, quaternion = self.simulation.cube_pose(name)
            message = TransformStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'world'
            message.child_frame_id = name
            target = message.transform
            target.translation.x, target.translation.y, target.translation.z = map(
                float, position)
            (target.rotation.w, target.rotation.x,
             target.rotation.y, target.rotation.z) = map(float, quaternion)
            transforms.append(message)
        self.frames.sendTransform(transforms)

    @staticmethod
    def _box(index, frame, size, colour):
        marker = Marker()
        marker.header.frame_id = frame
        marker.frame_locked = True  # follow the frame, like the arm does
        marker.ns = 'scene'
        marker.id = index
        marker.type = Marker.CUBE
        marker.pose.orientation.w = 1.0
        marker.scale.x, marker.scale.y, marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 1.0
        return marker

    def _draw(self):
        if self.camera:
            size, centre, colour = (0.60, 0.36), (0.0, 0.10), (0.97, 0.97, 0.97)
        else:
            size, centre, colour = (0.50, 0.36), (-0.05, 0.07), (0.86, 0.87, 0.89)
        plate = self._box(0, 'world', (*size, 0.01), colour)
        plate.pose.position.x, plate.pose.position.y = centre
        plate.pose.position.z = -0.006
        cubes = [
            self._box(index + 1, name, (CUBE_SIZE,) * 3, CUBE_COLOURS[index % len(CUBE_COLOURS)])
            for index, name in enumerate(self.simulation.cubes)]
        self.markers.publish(MarkerArray(markers=[plate, *cubes]))


def main(args=None):
    rclpy.init(args=args)
    node = PhysicsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
