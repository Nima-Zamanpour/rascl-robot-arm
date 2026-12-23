"""Kinematic cube world: cubes stick to the gripper and rest on each other."""

from dataclasses import dataclass, field
import math

import numpy as np

from .arm_model import CUBE_SIZE

GRASP_RADIUS = 0.015      # how well the gripper must be centred on a cube
RELEASE_MARGIN = 0.0005


@dataclass
class Cube:
    position: np.ndarray
    yaw: float
    offset: np.ndarray = field(default_factory=lambda: np.zeros(3))


def _rotate(vector, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([c * vector[0] - s * vector[1], s * vector[0] + c * vector[1], vector[2]])


class Scene:
    def __init__(self, stacks):
        """``stacks`` lists (x, y, number of cubes), positions in metres."""
        self.cubes = [
            Cube(np.array([x, y, (level + 0.5) * CUBE_SIZE]), math.atan2(y, x))
            for x, y, count in stacks for level in range(count)]
        self.held = None

    def update(self, grasp, azimuth: float, opening: float) -> float:
        """Advance the scene; returns the opening limited by a held cube."""
        grasp = np.asarray(grasp, dtype=float)
        if self.held is None and opening <= CUBE_SIZE:
            distance, cube = min(
                ((np.linalg.norm(cube.position - grasp), cube) for cube in self.cubes),
                key=lambda item: item[0])
            if distance < GRASP_RADIUS:
                self.held = cube
                cube.offset = _rotate(cube.position - grasp, -azimuth)
                cube.yaw = azimuth
        elif self.held is not None and opening > CUBE_SIZE + RELEASE_MARGIN:
            self._drop(self.held)
            self.held = None
        if self.held is not None:
            self.held.position = grasp + _rotate(self.held.offset, azimuth)
            self.held.yaw = azimuth
            return max(opening, CUBE_SIZE)
        return opening

    def _drop(self, cube):
        below = [
            other.position[2] for other in self.cubes
            if other is not cube and other.position[2] < cube.position[2]
            and np.hypot(*(other.position - cube.position)[:2]) < CUBE_SIZE / 2.0]
        cube.position = cube.position.copy()
        cube.position[2] = max(below) + CUBE_SIZE if below else CUBE_SIZE / 2.0
