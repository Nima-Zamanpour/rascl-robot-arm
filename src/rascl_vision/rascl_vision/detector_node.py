"""Publish the cubes that the camera sees on the indexed plate."""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_best_available
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .detector import CUBE, CubeDetector


class DetectorNode(Node):
    def __init__(self):
        super().__init__('cube_detector')
        self.plate_frame = str(self.declare_parameter('plate_frame', 'world').value)
        self.detector = None
        self.detections = self.create_publisher(Detection3DArray, 'cube_detections', 10)
        self.annotated = self.create_publisher(Image, 'camera/annotated', 1)
        self.create_subscription(CameraInfo, 'camera/camera_info', self._info, 10)
        # Works with the simulated camera (reliable) and with drivers that are not.
        self.create_subscription(
            Image, 'camera/image_raw', self._image, qos_profile_best_available)

    def _info(self, message: CameraInfo):
        if self.detector is None:
            self.detector = CubeDetector(message.k)
            self.get_logger().info('Camera parameters received')

    def _image(self, message: Image):
        if self.detector is None:
            return
        if message.encoding != 'rgb8':
            self.get_logger().error(f'Unsupported image encoding {message.encoding}', once=True)
            return
        image = np.frombuffer(message.data, np.uint8).reshape(
            message.height, message.step)[:, :3 * message.width].reshape(
                message.height, message.width, 3)
        view, cubes = self.detector.detect(image)

        # The stamp of the image is kept: it tells when the cubes were there.
        result = Detection3DArray()
        result.header.stamp = message.header.stamp
        result.header.frame_id = self.plate_frame
        for cube in cubes:
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = cube.colour
            hypothesis.hypothesis.score = cube.overlap
            pose = hypothesis.pose.pose
            pose.position.x, pose.position.y, pose.position.z = cube.x, cube.y, CUBE / 2.0
            pose.orientation.z = math.sin(cube.yaw / 2.0)
            pose.orientation.w = math.cos(cube.yaw / 2.0)
            detection = Detection3D()
            detection.header = result.header
            detection.results.append(hypothesis)
            detection.bbox.center = pose
            detection.bbox.size.x = detection.bbox.size.y = detection.bbox.size.z = CUBE
            result.detections.append(detection)
        self.detections.publish(result)

        if self.annotated.get_subscription_count():
            picture = self.detector.annotate(image, view, cubes)
            drawn = Image()
            drawn.header = message.header
            drawn.height, drawn.width = picture.shape[:2]
            drawn.encoding, drawn.step = 'rgb8', 3 * picture.shape[1]
            drawn.data = picture.tobytes()
            self.annotated.publish(drawn)


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
