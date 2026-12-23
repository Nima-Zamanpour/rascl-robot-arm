"""Run a planned trajectory in the physics simulation and report what happened."""

from dataclasses import dataclass, field

import numpy as np

from .physics import ArmSimulation


@dataclass
class Rehearsal:
    cubes: dict                                      # name -> final position
    tilt: dict                                       # name -> final tilt (rad)
    touching: set                                    # contacts at the end
    snapshots: list = field(default_factory=list)    # cube positions at the checkpoints
    collisions: list = field(default_factory=list)   # (time, part, part)


def _expected(pair, lowest_gap):
    """Contacts that belong to the task: plate, grip, and stacked cubes."""
    first, second = pair
    if first.startswith('cube') and second.startswith('cube'):
        return lowest_gap > 0.03                     # one on top of the other
    return first.startswith('cube') and (second == 'plate' or second.startswith('finger'))


def rehearse(points, stacks, checkpoints=(), settle: float = 1.0) -> Rehearsal:
    """Execute ``points`` (gripper relative to the ready opening) and watch contacts.

    ``checkpoints`` are times at which to record all cube positions.
    """
    simulation = ArmSimulation(stacks, start=points[0].positions[:3])
    result = Rehearsal({}, {}, set())
    previous = points[0].time
    for point in points:
        simulation.command = np.asarray(point.positions, dtype=float)
        simulation.step(max(point.time - previous, 0.002))
        previous = point.time
        while len(result.snapshots) < len(checkpoints) and (
                point.time >= checkpoints[len(result.snapshots)] - 1e-6):
            result.snapshots.append(
                {name: simulation.cube_pose(name)[0] for name in simulation.cubes})
        held = set()
        for pair in simulation.contacts():
            gap = 0.0
            if pair[0].startswith('cube') and pair[1].startswith('cube'):
                gap = abs(simulation.cube_pose(pair[0])[0][2] - simulation.cube_pose(pair[1])[0][2])
            if pair[1].startswith('finger'):
                held.add(pair[0])
            if not _expected(pair, gap):
                result.collisions.append((point.time, *pair))
        if len(held) > 1:
            result.collisions.append((point.time, *sorted(held)))
    simulation.step(settle)
    for name in simulation.cubes:
        position, (w, x, y, z) = simulation.cube_pose(name)
        result.cubes[name] = position
        result.tilt[name] = float(np.arccos(np.clip(1.0 - 2.0 * (x * x + y * y), -1.0, 1.0)))
    result.touching = simulation.contacts()
    return result
