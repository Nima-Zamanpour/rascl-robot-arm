"""Turn a cube on the plate by pushing it with the side of the closed gripper.

The arm has no wrist, so it can only grip a cube that points along the arm. A
push slightly off the cube's centre turns it steadily. How far to push for a given
angle was computed with the physics simulation (tools/generate_nudges.py).
"""

import csv
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np
from rascl_vision.detector import wrap_quarter

from .arm_model import gripper_angles, solve

CLOSED = 780.0              # gripper motor, from the ready opening: just before the stop
START_DISTANCE = 0.062      # metres from the cube centre to the gripper centre
FREE_TRAVEL = 0.008         # metres before the gripper touches the cube
SHOVE_START = 0.050         # like START_DISTANCE, for moving a cube along the arm
SHOVE_REACH = 0.033         # gripper centre to cube centre while shoving
PUSH_HEIGHT = 0.024
SAFE_HEIGHT = 0.10
RETREAT = 0.015             # metres back before lifting
PUSH_SPEED = 0.03           # metres per second
TABLE = Path(__file__).with_name('nudges.csv')


@dataclass
class Nudge:
    """A push that turns a cube, and what it is expected to do."""

    offset: float           # metres from the cube centre, towards the base if negative
    travel: float           # metres
    error_after: float      # expected remaining angle (rad)
    shift: tuple            # expected cube movement: outwards, sideways (metres)

    def shortened(self, part: float) -> float:
        """Travel that turns the cube only part of the way."""
        return FREE_TRAVEL + part * (self.travel - FREE_TRAVEL)


def grip_error(x: float, y: float, yaw: float) -> float:
    """How far a cube is turned from the direction the gripper needs (rad)."""
    azimuth = math.atan2(y, x)
    if azimuth < -math.pi / 2.0:
        azimuth += 2.0 * math.pi
    joints = solve((x, y, 0.02), (0.8 * (azimuth - math.pi / 2.0), 0.6, -0.6))
    return wrap_quarter(yaw - gripper_angles(joints)[0])


def nudge_waypoints(position, side: int, offset: float, travel: float) -> list:
    """Path of a push. ``side`` is +1 to push counterclockwise, seen from above."""
    azimuth = math.atan2(position[1], position[0])
    if azimuth < -math.pi / 2.0:
        azimuth += 2.0 * math.pi
    radius = math.hypot(*position) + offset

    def at(distance, height):
        return (azimuth + side * distance / radius, radius, height, CLOSED)

    end = travel - START_DISTANCE
    back = max(end - RETREAT, -START_DISTANCE)
    return [
        (at(-START_DISTANCE, SAFE_HEIGHT), 2.0),
        (at(-START_DISTANCE, PUSH_HEIGHT), 1.5),
        (at(end, PUSH_HEIGHT), 0.8 + travel / PUSH_SPEED),
        (at(back, PUSH_HEIGHT), 0.6),
        (at(back, SAFE_HEIGHT), 1.2),
    ]


def shove_waypoints(position, direction: int, distance: float) -> list:
    """Path that moves a cube away from the base (+1) or towards it (-1)."""
    azimuth = math.atan2(position[1], position[0])
    if azimuth < -math.pi / 2.0:
        azimuth += 2.0 * math.pi
    radius = math.hypot(*position)

    def at(along, height):
        return (azimuth, radius + direction * along, height, CLOSED)

    end = distance - SHOVE_REACH
    return [
        (at(-SHOVE_START, SAFE_HEIGHT), 2.0),
        (at(-SHOVE_START, PUSH_HEIGHT), 1.5),
        (at(end, PUSH_HEIGHT), 0.8 + (end + SHOVE_START) / PUSH_SPEED),
        (at(end - RETREAT, PUSH_HEIGHT), 0.6),
        (at(end - RETREAT, SAFE_HEIGHT), 1.2),
    ]


class NudgeTable:
    def __init__(self, path=TABLE):
        with Path(path).open(newline='') as stream:
            rows = [[float(value) for value in row] for row in list(csv.reader(stream))[1:]]
        self.rows = np.array(rows)

    def lookup(self, radius: float, error: float) -> Nudge:
        """The push that best squares a cube turned by ``error`` (rad)."""
        radii = np.unique(self.rows[:, 0])
        rows = self.rows[self.rows[:, 0] == radii[np.abs(radii - 1000.0 * radius).argmin()]]
        rows = rows[np.sign(rows[:, 1]) == np.sign(error)]
        order = np.argsort(rows[:, 1])
        angles, columns = rows[order, 1], rows[order, 2:].T
        degrees = float(np.clip(math.degrees(error), angles[0], angles[-1]))
        nearest = np.abs(angles - degrees).argmin()
        offset, travel, after, outwards, sideways = columns
        same = offset == offset[nearest]          # interpolate only within one kind of push
        travel, after, outwards, sideways = (
            float(np.interp(degrees, angles[same], column[same]))
            for column in (travel, after, outwards, sideways))
        return Nudge(float(offset[nearest]) / 1000.0, travel / 1000.0, math.radians(after),
                     (outwards / 1000.0, sideways / 1000.0))
