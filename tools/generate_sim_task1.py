#!/usr/bin/env python3
"""Plan the Task 1 stacking trajectory for the simulated arm.

Uses the same cube layout, minimum-jerk profile and file format as the real
Task 1. The path is planned in space (azimuth, radius, height) on the URDF model,
because the real trajectory relies on measurements of the physical arm.

Usage: python3 tools/generate_sim_task1.py
"""

import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent
TASKS = REPO / 'src' / 'rascl_wp3_ss26_group2'
SIMULATION = REPO / 'src' / 'rascl_simulation'
sys.path[:0] = [str(TASKS), str(SIMULATION)]

from rascl_simulation.arm_model import CUBE_SIZE, solve  # noqa: E402
from rascl_wp3_ss26_group2.trajectory import (  # noqa: E402
    TrajectoryPoint, concatenate_segments, write_csv)

JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint', 'gripper_shaft_joint')
OPEN, GRIP = 0.0, 420.0
TRAVEL, VERTICAL, GRIPPER = 3.0, 2.0, 1.5   # seconds per move
CLEARANCE = 0.055                           # metres above a stack
PERIOD = 0.02


def plan(layout):
    waypoints = []

    def move_cube(source, source_level, target, target_level):
        def spot(position, height, gripper):
            x, y = (value / 1000.0 for value in position)
            return [np.arctan2(y, x), np.hypot(x, y), height, gripper]

        pick = (source_level + 0.5) * CUBE_SIZE
        place = (target_level + 0.5) * CUBE_SIZE
        above_pick = pick + CLEARANCE
        above_place = place + CLEARANCE
        lift = max(above_pick, above_place)
        steps = [
            (spot(source, above_pick, OPEN), TRAVEL),
            (spot(source, pick, OPEN), VERTICAL),
            (spot(source, pick, GRIP), GRIPPER),
            (spot(source, lift, GRIP), VERTICAL),
            (spot(target, lift, GRIP), TRAVEL),
            (spot(target, place, GRIP), VERTICAL),
            (spot(target, place, OPEN), GRIPPER),
            (spot(target, above_place, OPEN), VERTICAL),
        ]
        if not waypoints:
            steps[0] = (steps[0][0], 0.5)
        waypoints.extend(steps)

    move_cube(layout['cube1'], 0, layout['goal'], 0)
    move_cube(layout['pair'], 1, layout['park'], 0)
    move_cube(layout['pair'], 0, layout['goal'], 1)
    move_cube(layout['park'], 0, layout['goal'], 2)

    joints = np.array([0.5, 0.4, -0.4])
    points = []
    for point in concatenate_segments(waypoints, PERIOD):
        azimuth, radius, height, gripper = point.positions
        joints = solve(
            (radius * np.cos(azimuth), radius * np.sin(azimuth), height), joints)
        values = np.append(joints, gripper)
        points.append(TrajectoryPoint(point.time, values, np.zeros(4), np.zeros(4)))
    return points


if __name__ == '__main__':
    layout_file = TASKS / 'data' / 'task1_layout.yaml'
    points = plan(yaml.safe_load(layout_file.read_text(encoding='utf-8')))
    output = SIMULATION / 'data' / 'sim_task1_trajectory.csv'
    write_csv(output, JOINTS, points)
    values = np.array([point.positions for point in points])
    print(f'{len(points)} points, {points[-1].time:.1f} s -> {output.name}')
    for name, column in zip(JOINTS, values.T):
        print(f'  {name}: {column.min():.3f} to {column.max():.3f} rad')
