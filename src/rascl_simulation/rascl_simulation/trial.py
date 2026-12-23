"""Run the sorting task in fast simulation, with the camera in the loop."""

from dataclasses import dataclass, field
import math

import cv2
import numpy as np
from rascl_vision import plate
from rascl_vision.detector import CubeDetector

from .arm_model import CUBE_SIZE
from .camera import MATRIX, ArmCamera
from .physics import ArmSimulation, Plate
from .sorting import GOALS, Look, Sorter, start_joints

COLOURS = ('blue', 'orange', 'green')       # of cube1, cube2, cube3


def printed_plate() -> Plate:
    return Plate(cv2.imencode('.png', plate.draw())[1].tobytes(), plate.CENTRE, plate.SIZE)


def random_layout(seed: int, spacing: float = 0.085) -> list:
    """Three cubes at random positions and angles in the left half of the plate."""
    rng = np.random.default_rng(seed)
    while True:
        azimuth = np.radians(rng.uniform(80.0, 180.0, 3))
        radius = rng.uniform(0.140, 0.245, 3)
        spots = np.column_stack([radius * np.cos(azimuth), radius * np.sin(azimuth)])
        gaps = [np.hypot(*(spots[i] - spots[j])) for i, j in ((0, 1), (0, 2), (1, 2))]
        if min(gaps) > spacing:
            return [(x, y, 1, yaw) for (x, y), yaw in zip(spots, rng.uniform(0, math.pi / 2, 3))]


@dataclass
class Trial:
    errors: dict                    # colour -> true distance from the goal (metres)
    seen: dict                      # colour -> the same, measured by the camera
    nudges: int
    seconds: float                  # simulated time
    log: list = field(default_factory=list)
    collisions: list = field(default_factory=list)

    @property
    def sorted(self) -> bool:
        return all(error < 0.01 for error in self.errors.values())


def _unexpected(pair, label) -> bool:
    """Only the cube being handled may be touched, and only by the fingers."""
    cube, part = pair
    if not cube.startswith('cube'):
        return True
    if part.startswith('finger'):
        return COLOURS[int(cube[4:]) - 1] not in label
    return part != 'plate'


def run_trial(layout, on_view=None) -> Trial:
    simulation = ArmSimulation(layout, start=start_joints(), plate=printed_plate())
    camera, detector = ArmCamera(simulation), CubeDetector(MATRIX)
    goals = {colour: plate.square_centre(name) for colour, name in GOALS.items()}
    result = Trial({}, {}, 0, 0.0)
    sorter = Sorter(goals, result.log.append)
    task = sorter.run()
    answer = None
    while True:
        try:
            step = task.send(answer)
        except StopIteration as end:
            final = end.value
            break
        if isinstance(step, Look):
            simulation.step(0.4)
            result.seconds += 0.4
            image = camera.image()
            view, answer = detector.detect(image)
            if on_view:
                on_view(detector.annotate(image, view, answer), answer, simulation)
            continue
        previous = 0.0
        for point in step.points:
            simulation.command = point.positions
            simulation.step(max(point.time - previous, 0.002))
            previous = point.time
            for pair in simulation.contacts():
                if _unexpected(pair, step.label) and (step.label, *pair) not in result.collisions:
                    result.collisions.append((step.label, *pair))
        result.seconds += previous
        answer = float(simulation.motor_positions[3])
    camera.close()
    for name, colour in zip(simulation.cubes, COLOURS):
        position = simulation.cube_pose(name)[0]
        flat = abs(position[2] - CUBE_SIZE / 2.0) < 0.002
        result.errors[colour] = float(np.hypot(*(position[:2] - goals[colour]))) if flat else 1.0
        if colour in final:
            result.seen[colour] = float(
                np.hypot(final[colour].x - goals[colour][0], final[colour].y - goals[colour][1]))
    result.nudges = sorter.nudges
    return result
