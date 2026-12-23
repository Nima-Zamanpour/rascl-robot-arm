"""Outlines of the gripper and the cubes seen from above, to keep them apart."""

import math

import numpy as np

from .arm_model import CUBE_SIZE

# Outer half width of the two fingers, along the direction in which they close.
OPEN_WIDTH, CLOSED_WIDTH = 0.0400, 0.0262
# The fingers lean towards the base higher up, so they need more room on that side.
INWARDS, OUTWARDS = 0.024, 0.014
UPRIGHT_RADIUS, LEAN = 0.22, 0.5    # further out the whole gripper leans over
SIDE_OFFSET = 0.012
MARGIN = 0.004


def _rectangle(centre, angle, back, front, side):
    along = np.array([math.cos(angle), math.sin(angle)])
    across = np.array([-along[1], along[0]])
    return np.array([centre + x * along + y * across for x, y in (
        (front, side), (-back, side), (-back, -side), (front, -side))])


def _gripper_angle(centre):
    # The gripper sits slightly beside the line from the base to the cube.
    return math.atan2(centre[1], centre[0]) - SIDE_OFFSET / math.hypot(centre[0], centre[1])


def gripper(centre, half_width):
    """Outline of the lowered gripper at a position on the plate, with a margin."""
    centre = np.asarray(centre, dtype=float)
    lean = LEAN * max(0.0, math.hypot(centre[0], centre[1]) - UPRIGHT_RADIUS)
    return _rectangle(centre, _gripper_angle(centre),
                      INWARDS + lean + MARGIN, OUTWARDS + MARGIN, half_width + MARGIN)


def cube(x, y, yaw):
    half = CUBE_SIZE / 2.0
    return _rectangle(np.array([x, y]), yaw, half, half, half)


def turning_cube(x, y):
    """Room for a cube at any angle."""
    half = CUBE_SIZE / math.sqrt(2.0) + MARGIN / 2.0
    angles = np.arange(8) * math.pi / 4.0
    return np.array([x, y]) + half * np.column_stack([np.cos(angles), np.sin(angles)])


def overlap(first, second) -> bool:
    """Whether two convex outlines overlap (separating axis test)."""
    for outline in (first, second):
        edges = np.roll(outline, -1, axis=0) - outline
        normals = np.column_stack([-edges[:, 1], edges[:, 0]])
        a, b = first @ normals.T, second @ normals.T
        if np.any((a.max(axis=0) <= b.min(axis=0)) | (b.max(axis=0) <= a.min(axis=0))):
            return False
    return True
