"""Map motor angles to the URDF model, and back.

The driver's joint angles are zero where the drives find their home sensors,
which is not the zero pose of the URDF. The constants below were fitted to the
15 measured grasp points in calib_points.csv: with them, the URDF reproduces the
measured cube positions to about 5 mm RMS (3 mm in height).

All 15 points were taken at one height, so the vertical motion of the model is
not verified. Use this for simulation, not for commanding the real arm.
"""

import math

import numpy as np

# model angle = SCALE * motor angle + OFFSET (shoulder, upper arm, lower arm)
SCALE = np.array([1.25, 1.0, -1.0])
OFFSET = np.array([1.4872, -1.4972, 1.8041])

# Point between the finger pads, in the gripper_base frame (metres).
GRASP_POINT = np.array([0.0, 0.0986, 0.025])

CUBE_SIZE = 0.040

# Finger opening (metres) for a distance of the gripper motor from the closed end
# stop (radians). Measured on the robot, see wp3.yaml: closed, holding a cube,
# and the ready opening of about a cube plus 9-10 mm per side.
SHAFT_FROM_CLOSED = (0.0, 439.0, 800.0)
OPENING = (0.031, 0.040, 0.059)
MIN_OPENING, MAX_OPENING = 0.031, 0.061

# Crank and link of the finger mechanism (metres).
CRANK_RADIUS = 0.015
LINK_VECTOR = np.array([-0.0155, 0.0195])
HINGE_HEIGHT = 0.0247  # finger hinge above the crank centre when closed


def _transform(xyz, rpy=(0.0, 0.0, 0.0)):
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    matrix[:3, 3] = xyz
    return matrix


# Joint origins, copied from the URDF (test_arm_model.py keeps them in step).
ORIGINS = {
    'shoulder_joint': ((0.0, 0.0, 0.057441), (0.0, 0.0, 0.0)),
    'upperarm_joint': ((-0.01, -0.006, 0.066), (-1.570796327, 0.0, 0.0)),
    'lowerarm_joint': ((0.17, 0.08, 0.0), (0.0, 0.0, 0.0)),
    'gripper_base_joint': ((0.09, 0.0, 0.043), (3.14159, 0.0, 1.570796327)),
}
_CHAIN = [_transform(*origin) for origin in ORIGINS.values()]


def motor_to_model(motor):
    return SCALE * np.asarray(motor, dtype=float) + OFFSET


def model_to_motor(model):
    return (np.asarray(model, dtype=float) - OFFSET) / SCALE


def _gripper_pose(motor) -> np.ndarray:
    pose = np.eye(4)
    for origin, angle in zip(_CHAIN, (*motor_to_model(motor), 0.0)):
        pose = pose @ origin @ _transform((0.0, 0.0, 0.0), (0.0, 0.0, angle))
    return pose


def grasp_position(motor) -> np.ndarray:
    """Position between the finger pads for the given motor angles."""
    pose = _gripper_pose(motor)
    return pose[:3, :3] @ GRASP_POINT + pose[:3, 3]


def gripper_angles(motor) -> tuple:
    """Rotation about the vertical and tilt of the gripper (rad).

    The rotation is the direction in which a cube must point to be gripped. The
    tilt is zero when the fingers point straight down and positive outwards.
    """
    pose = _gripper_pose(motor)
    yaw = math.atan2(pose[0, 2], -pose[1, 2])     # the fingers close along the z axis
    fingers = pose[:3, 1]
    outward = fingers[0] * math.cos(yaw) + fingers[1] * math.sin(yaw)
    return yaw, math.atan2(outward, -fingers[2])


def solve(target, seed, tolerance: float = 1e-6) -> np.ndarray:
    """Motor angles that place the finger pads around ``target`` (metres)."""
    target = np.asarray(target, dtype=float)
    joints = np.asarray(seed, dtype=float).copy()
    step = 1e-6
    for _ in range(50):
        position = grasp_position(joints)
        error = target - position
        if np.linalg.norm(error) < tolerance:
            return joints
        jacobian = np.column_stack([
            (grasp_position(joints + step * axis) - position) / step for axis in np.eye(3)])
        update = np.linalg.solve(jacobian.T @ jacobian + 1e-9 * np.eye(3), jacobian.T @ error)
        joints += np.clip(update, -0.2, 0.2)
    raise ValueError(f'no solution for target {np.round(target, 3).tolist()}')


def finger_opening(from_closed: float) -> float:
    """Commanded gap between the fingers for a gripper motor position.

    Continues linearly beyond the measured range. A command past the closed stop
    or into a cube therefore pushes against it, like the real motor does.
    """
    first = (OPENING[1] - OPENING[0]) / (SHAFT_FROM_CLOSED[1] - SHAFT_FROM_CLOSED[0])
    last = (OPENING[2] - OPENING[1]) / (SHAFT_FROM_CLOSED[2] - SHAFT_FROM_CLOSED[1])
    if from_closed < SHAFT_FROM_CLOSED[1]:
        return OPENING[1] + first * (from_closed - SHAFT_FROM_CLOSED[1])
    return OPENING[1] + last * (from_closed - SHAFT_FROM_CLOSED[1])


def shaft_position(opening: float) -> float:
    """Gripper motor position, from the closed stop, for a measured gap."""
    first = (OPENING[1] - OPENING[0]) / (SHAFT_FROM_CLOSED[1] - SHAFT_FROM_CLOSED[0])
    last = (OPENING[2] - OPENING[1]) / (SHAFT_FROM_CLOSED[2] - SHAFT_FROM_CLOSED[1])
    return SHAFT_FROM_CLOSED[1] + (opening - OPENING[1]) / (
        first if opening < OPENING[1] else last)


def finger_joints(opening: float) -> dict:
    """URDF joint values of the finger mechanism for a pad gap."""
    travel = (opening - MIN_OPENING) / 2.0
    height = HINGE_HEIGHT + travel
    length = float(np.hypot(*LINK_VECTOR))
    low, high = 0.0, math.pi / 2.0
    for _ in range(40):
        crank = (low + high) / 2.0
        reach = CRANK_RADIUS * math.sin(crank) + math.sqrt(
            length**2 - (CRANK_RADIUS * math.cos(crank))**2)
        low, high = (crank, high) if reach < height else (low, crank)
    pin = np.array([-CRANK_RADIUS * math.cos(crank), CRANK_RADIUS * math.sin(crank)])
    link = np.array([0.0, height]) - pin
    # Rotation about y that turns the link from its zero direction to `link`.
    swing = math.atan2(link[0], link[1]) - math.atan2(LINK_VECTOR[0], LINK_VECTOR[1])
    return {
        'gripper_shaft_joint': crank,
        'gripper_swing1_joint': swing - crank,
        'gripper_swing2_joint': swing + math.pi - crank,
        'gripper_fork1_joint': travel,
        'gripper_fork2_joint': travel,
    }
