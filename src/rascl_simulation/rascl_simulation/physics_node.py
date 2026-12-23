"""Stand in for the motor drives: MuJoCo physics behind the ROS controllers.

The joint_state_topic_hardware_interface plugin sends the controller's motor
commands here and reads the simulated motor positions back, so the controller
sees tracking errors and the gripper stalling on a cube. The node also publishes
the arm in the URDF convention and the cubes for RViz.
"""

import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .arm_model import CUBE_SIZE, finger_joints
from .physics import ARM_JOINTS, ArmSimulation

MOTOR_JOINTS = (*ARM_JOINTS, 'gripper_shaft_joint')
CUBE_COLOURS = ((0.15, 0.49, 0.88), (0.96, 0.45, 0.19), (0.0, 0.72, 0.58))
PERIOD = 0.01


class PhysicsNode(Node):
    def __init__(self):
        super().__init__('physics_sim')
        # x, y (mm) and number of cubes for each starting stack.
        stacks = self.declare_parameter(
            'stacks', [-220.0, 120.0, 1.0, -30.0, 170.0, 2.0]).value
        self.simulation = ArmSimulation([
            (stacks[i] / 1000.0, stacks[i + 1] / 1000.0, int(stacks[i + 2]))
            for i in range(0, len(stacks), 3)])
        self.motors = self.create_publisher(JointState, 'robot_joint_states', 10)
        self.model = self.create_publisher(JointState, 'model_joint_states', 10)
        self.markers = self.create_publisher(MarkerArray, 'scene', 10)
        self.frames = TransformBroadcaster(self)
        self.create_subscription(JointState, 'robot_joint_commands', self._command, 10)
        self.ticks = 0
        self.last = time.monotonic()
        self.create_timer(PERIOD, self._tick)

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
        plate = self._box(0, 'world', (0.50, 0.36, 0.01), (0.86, 0.87, 0.89))
        plate.pose.position.x, plate.pose.position.y, plate.pose.position.z = -0.05, 0.07, -0.006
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
