"""Show the arm and the cubes in RViz while the real control stack runs.

Listens to the motor angles on /joint_states, publishes the matching URDF joint
angles on /model_joint_states and draws the cubes as markers.
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from .arm_model import CUBE_SIZE, finger_joints, finger_opening, grasp_position, motor_to_model
from .scene import Scene

ARM_JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')
GRIPPER_JOINT = 'gripper_shaft_joint'
CUBE_COLOURS = ((0.15, 0.49, 0.88), (0.96, 0.45, 0.19), (0.0, 0.72, 0.58))


class SimViewer(Node):
    def __init__(self):
        super().__init__('sim_viewer')
        # x, y (mm) and number of cubes for each starting stack.
        stacks = self.declare_parameter(
            'stacks', [-220.0, 120.0, 1.0, -30.0, 170.0, 2.0]).value
        # Simulated shaft position of the closed end stop. The task nodes close
        # by gripper_full_stroke at startup and treat the result as closed.
        self.closed_end = float(self.declare_parameter('closed_end', 1300.0).value)
        self.scene = Scene([
            (stacks[i] / 1000.0, stacks[i + 1] / 1000.0, int(stacks[i + 2]))
            for i in range(0, len(stacks), 3)])
        self.states = self.create_publisher(JointState, 'model_joint_states', 10)
        self.markers = self.create_publisher(MarkerArray, 'scene', 10)
        self.create_subscription(JointState, 'joint_states', self._joint_state, 10)
        self.messages = 0

    def _joint_state(self, message: JointState):
        values = dict(zip(message.name, message.position))
        if not all(name in values for name in (*ARM_JOINTS, GRIPPER_JOINT)):
            return
        motor = [values[name] for name in ARM_JOINTS]
        if any(math.isnan(value) for value in motor):
            return
        grasp = grasp_position(motor)
        opening = finger_opening(self.closed_end - values[GRIPPER_JOINT])
        opening = self.scene.update(grasp, motor_to_model(motor)[0], opening)

        joints = dict(zip(ARM_JOINTS, motor_to_model(motor).tolist()))
        joints.update(finger_joints(opening))
        state = JointState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.name = list(joints)
        state.position = [float(value) for value in joints.values()]
        self.states.publish(state)

        self.messages += 1
        if self.messages % 3 == 0:
            self._draw()

    def _marker(self, index, kind, position, size, colour, yaw=0.0):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.ns = 'scene'
        marker.id = index
        marker.type = kind
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(
            float, position)
        marker.pose.orientation.z = math.sin(yaw / 2.0)
        marker.pose.orientation.w = math.cos(yaw / 2.0)
        marker.scale.x, marker.scale.y, marker.scale.z = size
        marker.color.r, marker.color.g, marker.color.b = colour
        marker.color.a = 1.0
        return marker

    def _draw(self):
        array = MarkerArray()
        array.markers.append(self._marker(
            0, Marker.CUBE, (-0.05, 0.07, -0.006), (0.50, 0.36, 0.01), (0.86, 0.87, 0.89)))
        for index, cube in enumerate(self.scene.cubes):
            array.markers.append(self._marker(
                index + 1, Marker.CUBE, cube.position, (CUBE_SIZE,) * 3,
                CUBE_COLOURS[index % len(CUBE_COLOURS)], cube.yaw))
        self.markers.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = SimViewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
