"""Shared ROS helpers for the WP3 task nodes."""

import math
from pathlib import Path

import rclpy
from sensor_msgs.msg import JointState

from .kinematics import ARM_JOINTS, GRIPPER_JOINT


def joint_values(message: JointState, names: tuple[str, ...]) -> list[float] | None:
    """The positions of these joints, or None while any of them is unknown.

    The controller reports NaN until the first message from the drives arrives.
    """
    values = dict(zip(message.name, message.position))
    if not all(math.isfinite(values.get(name, math.nan)) for name in names):
        return None
    return [float(values[name]) for name in names]


def parameter_path(node, name: str, default: str) -> Path:
    value = str(node.declare_parameter(name, default).value).strip()
    if not value:
        raise ValueError(f'{name} must be configured')
    return Path(value).expanduser()


def arm_joint_names() -> tuple[str, ...]:
    return ARM_JOINTS


def gripper_joint_name() -> str:
    return GRIPPER_JOINT


def spin_node(node) -> None:
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
