"""The simulated camera on the outer side of the gripper."""

import math

import mujoco
import numpy as np

WIDTH, HEIGHT = 640, 480
FIELD_OF_VIEW = 60.0                        # degrees, vertical
POSITION = (-0.055, 0.030, 0.025)           # lens, in the gripper_base frame (metres)
TILT = math.radians(7.0)                   # from the finger direction (+y) towards the fingers
# Image axes in the gripper_base frame. The top of the image points away from the base.
RIGHT, UP = (0.0, 0.0, 1.0), (-math.cos(TILT), math.sin(TILT), 0.0)

FOCAL_LENGTH = HEIGHT / 2.0 / math.tan(math.radians(FIELD_OF_VIEW / 2.0))
MATRIX = np.array([
    [FOCAL_LENGTH, 0.0, (WIDTH - 1) / 2.0],
    [0.0, FOCAL_LENGTH, (HEIGHT - 1) / 2.0],
    [0.0, 0.0, 1.0],
])


class ArmCamera:
    """Renders what the camera sees. Use it from one thread only."""

    def __init__(self, simulation):
        self.simulation = simulation
        self.renderer = mujoco.Renderer(simulation.model, HEIGHT, WIDTH)

    def image(self) -> np.ndarray:
        """RGB image of the current state."""
        self.renderer.update_scene(self.simulation.data, camera='arm_camera')
        return self.renderer.render()

    def close(self):
        self.renderer.close()
