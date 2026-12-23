#!/usr/bin/env python3
"""Plan the Task 1 stacking trajectory for the simulated arm.

Uses the same cube layout, minimum-jerk profile and file format as the real
Task 1. The path is planned in space (azimuth, radius, height) on the URDF model,
because the real trajectory relies on measurements of the physical arm.

Cubes are carried above everything that stands on the plate. The plan is then
rehearsed in the physics simulation. The gripper tilts differently at the pick
and place positions, so cubes shift a little when they are set down; the measured
shift is fed back into the plan, like the radial compensation on the real robot.

Usage: python3 tools/generate_sim_task1.py      (needs: pip install mujoco)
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
from rascl_simulation.rehearsal import rehearse  # noqa: E402
from rascl_wp3_ss26_group2.trajectory import (  # noqa: E402
    TrajectoryPoint, concatenate_segments, write_csv)

JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint', 'gripper_shaft_joint')
OPEN, GRIP = 0.0, 420.0
TRAVEL, VERTICAL, GRIPPER = 3.0, 2.0, 1.5   # seconds per move
RETREAT = 0.055                             # metres above a cube after release
CARRY_CLEARANCE = 0.015                     # metres between a carried cube and others
CARRIED_HALF_HEIGHT = 0.029                 # a cube tilted by up to 45 degrees
PERIOD = 0.02
MOVES = (
    # cube, from, level, to, level
    ('cube1', 'cube1', 0, 'goal', 0),
    ('cube3', 'pair', 1, 'park', 0),
    ('cube2', 'pair', 0, 'goal', 1),
    ('cube3', 'park', 0, 'goal', 2),
)


def plan(layout, offsets):
    """Trajectory and end time of each move; ``offsets`` shifts the placements (metres)."""
    spots = {name: np.array(layout[name]) / 1000.0 for name in ('cube1', 'pair', 'park', 'goal')}
    stacked = {'cube1': 1, 'pair': 2, 'park': 0, 'goal': 0}
    waypoints = []
    move_ends = []

    def at(position, height, gripper):
        return [np.arctan2(position[1], position[0]), np.hypot(*position), height, gripper]

    for index, (_, source, source_level, target, target_level) in enumerate(MOVES):
        pick, place = ((level + 0.5) * CUBE_SIZE for level in (source_level, target_level))
        start, end = spots[source], spots[target] + offsets[index]
        stacked[source] -= 1
        carry = max(stacked.values()) * CUBE_SIZE + CARRIED_HALF_HEIGHT + CARRY_CLEARANCE
        carry = max(carry, pick + RETREAT, place + CARRIED_HALF_HEIGHT)
        approach = max(carry, pick + RETREAT)
        waypoints += [
            (at(start, approach, OPEN), TRAVEL if waypoints else 0.5),
            (at(start, pick, OPEN), VERTICAL),
            (at(start, pick, GRIP), GRIPPER),
            (at(start, carry, GRIP), VERTICAL),
            (at(end, carry, GRIP), TRAVEL),
            (at(end, place, GRIP), VERTICAL),
            (at(end, place, OPEN), GRIPPER),
            (at(end, place + RETREAT, OPEN), VERTICAL),
        ]
        stacked[target] += 1
        move_ends.append(sum(duration for _, duration in waypoints))

    joints = np.array([0.5, 0.4, -0.4])
    points = []
    for point in concatenate_segments(waypoints, PERIOD):
        azimuth, radius, height, gripper = point.positions
        joints = solve((radius * np.cos(azimuth), radius * np.sin(azimuth), height), joints)
        points.append(TrajectoryPoint(
            point.time, np.append(joints, gripper), np.zeros(4), np.zeros(4)))
    return points, move_ends


def placement_errors(layout, points, move_ends):
    """Where each move really put its cube, relative to the layout."""
    stacks = [(*(np.array(layout['cube1']) / 1000.0), 1), (*(np.array(layout['pair']) / 1000.0), 2)]
    result = rehearse(points, stacks, move_ends)
    return [
        cubes[cube][:2] - np.array(layout[target]) / 1000.0
        for cubes, (cube, _, _, target, _) in zip(result.snapshots, MOVES)], result


def main():
    layout = yaml.safe_load((TASKS / 'data' / 'task1_layout.yaml').read_text(encoding='utf-8'))
    offsets = [np.zeros(2) for _ in MOVES]
    for attempt in range(10):
        points, move_ends = plan(layout, offsets)
        errors, result = placement_errors(layout, points, move_ends)
        worst = max(np.linalg.norm(error) for error in errors)
        print(f'rehearsal {attempt + 1}: placement errors (mm) '
              f'{[round(1000 * float(np.linalg.norm(error)), 1) for error in errors]}, '
              f'{len(result.collisions)} collisions')
        if worst < 0.001:
            break
        offsets = [offset - 0.8 * error for offset, error in zip(offsets, errors)]
    if result.collisions:
        sys.exit(f'collision at {result.collisions[0]}')

    output = SIMULATION / 'data' / 'sim_task1_trajectory.csv'
    write_csv(output, JOINTS, points)
    values = np.array([point.positions for point in points])
    print(f'{len(points)} points, {points[-1].time:.1f} s -> {output.name}')
    for name, column in zip(JOINTS, values.T):
        print(f'  {name}: {column.min():.3f} to {column.max():.3f} rad')


if __name__ == '__main__':
    main()
