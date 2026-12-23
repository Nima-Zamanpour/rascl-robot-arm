#!/usr/bin/env python3
"""Compute how far to push a cube to turn it square to the gripper.

Pushes a cube in the physics simulation for a range of distances from the base,
angles and off-centre positions. For each start it keeps the shortest push that
leaves the cube square, or the one that comes closest (it then needs another push).

Usage: python3 tools/generate_nudges.py      (needs: pip install mujoco)
"""

import csv
import math
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parent.parent
PACKAGES = ('rascl_wp3_ss26_group2', 'rascl_vision', 'rascl_simulation')
sys.path[:0] = [str(REPO / 'src' / name) for name in PACKAGES]

from rascl_simulation.arm_model import grasp_position, gripper_angles, solve  # noqa: E402
from rascl_simulation.motion import joint_trajectory  # noqa: E402
from rascl_simulation.nudging import (  # noqa: E402
    START_DISTANCE, TABLE, grip_error, nudge_waypoints)
from rascl_simulation.physics import ArmSimulation  # noqa: E402

AZIMUTH = math.radians(110.0)
RADII = range(135, 286, 15)                 # mm
ANGLES = range(3, 46, 3)                    # degrees
OFFSETS = (-14, -11, -8, -5, -2, 1)         # mm
MAX_TRAVEL = 0.075
SQUARE = 1.0                                # degrees
PERIOD = 0.04                               # seconds


def push(job):
    """Angle and position of the cube along one push."""
    radius, angle, offset = job
    side = 1 if angle > 0 else -1
    position = np.array([math.cos(AZIMUTH), math.sin(AZIMUTH)]) * radius / 1000.0
    waypoints = nudge_waypoints(position, side, offset / 1000.0, MAX_TRAVEL)[1:3]
    guess = (0.8 * (AZIMUTH - math.pi / 2.0), 0.4, -0.7)
    square = gripper_angles(solve((*position, 0.02), guess))[0]
    points = joint_trajectory(waypoints, guess, PERIOD)
    simulation = ArmSimulation(
        [(*position, 1, square + math.radians(angle))], start=points[0].positions[:3],
        start_from_closed=800.0 - waypoints[0][0][3])
    distance = math.hypot(*position) + offset / 1000.0
    record = []
    for point in points:
        simulation.command = np.append(point.positions[:3], 0.0)
        simulation.step(PERIOD)
        cube, (w, x, y, z) = simulation.cube_pose('cube1')
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        azimuth = math.atan2(*grasp_position(point.positions[:3])[1::-1])
        record.append((
            side * (azimuth - AZIMUTH) * distance + START_DISTANCE,
            math.degrees(grip_error(cube[0], cube[1], yaw)),
            1000.0 * (math.hypot(cube[0], cube[1]) - math.hypot(*position)),
            1000.0 * (math.atan2(cube[1], cube[0]) - AZIMUTH) * math.hypot(*position)))
    return job, np.array(record)


def main():
    jobs = [(radius, sign * angle, offset) for radius in RADII for angle in ANGLES
            for sign in (1, -1) for offset in OFFSETS]
    with Pool() as pool:
        results = pool.map(push, jobs, chunksize=8)
    best = {}
    for (radius, angle, offset), record in results:
        square = np.flatnonzero(np.abs(record[:, 1]) <= SQUARE)
        index = square[0] if len(square) else np.abs(record[:, 1]).argmin()
        # Continue to the zero crossing, which is at most a few millimetres further.
        close = record[index:, 0] <= record[index, 0] + 0.005
        index += np.abs(record[index:][close, 1]).argmin()
        travel, after, outwards, sideways = record[index]
        score = (max(abs(after) - SQUARE, 0.0), travel)
        if (radius, angle) not in best or score < best[radius, angle][0]:
            best[radius, angle] = (score, (offset, 1000.0 * travel, after, outwards, sideways))
    with TABLE.open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['radius_mm', 'angle_deg', 'offset_mm', 'travel_mm', 'angle_after_deg',
                         'outwards_mm', 'sideways_mm'])
        for (radius, angle), (_, values) in sorted(best.items()):
            writer.writerow([radius, angle, values[0], *(f'{value:.1f}' for value in values[1:])])
    print(f'{len(jobs)} pushes simulated, {len(best)} entries -> {TABLE.name}')


if __name__ == '__main__':
    main()
