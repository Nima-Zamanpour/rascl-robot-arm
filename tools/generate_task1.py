#!/usr/bin/env python3
"""Generate the task-1 offline minimum-jerk trajectory.

Input:  src/rascl_wp3_ss26_group2/data/task1_layout.yaml (cube layout, timing)
        src/rascl_wp3_ss26_group2/config/wp3.yaml (polar calibration)
Output: src/rascl_wp3_ss26_group2/data/task1_trajectory.csv

CSV columns: time_from_start, shoulder, upperarm, lowerarm, gripper.
The gripper column is RELATIVE to the ready opening (0 = ready/open,
gripper_close_delta = gripped); wp3_tsk1 anchors it at runtime after
referencing the claw against the closed end stop.

Move order (wp3 rules): cube1 -> tower L0, cube3 -> park, cube2 -> tower L1,
cube3 -> tower L2.

Usage (inside the container):
    python3 /root/ws/tools/generate_task1.py
"""

import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent
PACKAGE = REPO / 'src' / 'rascl_wp3_ss26_group2'
sys.path.insert(0, str(PACKAGE))

from rascl_wp3_ss26_group2.polar import (  # noqa: E402
    LIFT_RADIANS_PER_METRE, PolarPlane)
from rascl_wp3_ss26_group2.trajectory import (  # noqa: E402
    concatenate_segments, write_csv)

JOINT_NAMES = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint',
               'gripper_shaft_joint')


def load_polar() -> tuple[PolarPlane, float]:
    params = yaml.safe_load((PACKAGE / 'config' / 'wp3.yaml').read_text())
    p = params['wp3_tsk2']['ros__parameters']
    plane = PolarPlane(
        p['polar_origin_x'], p['polar_origin_y'], p['polar_azimuth_offset'],
        p['polar_tangential'], p['polar_table_radius'], p['polar_table_q2'],
        p['polar_table_q3'], shoulder_scale=p['polar_shoulder_scale'])
    return plane, float(p['gripper_close_delta'])


def main():
    layout = yaml.safe_load((PACKAGE / 'data' / 'task1_layout.yaml').read_text())
    plane, close_delta = load_polar()

    cube = float(layout['cube_size_mm']) / 1000.0
    travel_h = float(layout['travel_height'])
    place_h = float(layout['place_height'])
    t_travel = float(layout['travel_duration'])
    t_vert = float(layout['vertical_duration'])
    t_grip = float(layout['gripper_duration'])

    # Raising the fork shifts where the carried cube lands: measured on
    # hardware, a level-1 release lands ~20 mm OUTWARD of the cube below.
    # Compensate by solving for a radially shifted point per stack level
    # (outward positive); tune the layout values from observed drift.
    comp_table = [float(v) for v in layout.get('level_radial_comp_mm', [0.0, -20.0, -40.0])]

    # The tower stands at the annulus minimum, so its inward level
    # compensation lands BELOW the calibrated table. Offline generation may
    # extrapolate the posture branch linearly a little way past its ends
    # (the node's strict solver never does this for online cube picks).
    max_extrapolation = 0.05

    def interp_extrapolate(radius: float, values) -> float:
        radii = plane.radii
        if radius < radii[0]:
            slope = (values[1] - values[0]) / (radii[1] - radii[0])
            return float(values[0] + slope * (radius - radii[0]))
        if radius > radii[-1]:
            slope = (values[-1] - values[-2]) / (radii[-1] - radii[-2])
            return float(values[-1] + slope * (radius - radii[-1]))
        return float(np.interp(radius, radii, values))

    def posture(spot_mm, height: float, level: int = 0) -> np.ndarray:
        x, y = (float(v) / 1000.0 for v in spot_mm)
        comp = comp_table[level] / 1000.0
        if comp:
            radial = np.array([x, y]) - plane.origin
            radial /= np.linalg.norm(radial)
            x += radial[0] * comp
            y += radial[1] * comp
        delta = np.array([x, y]) - plane.origin
        distance = float(np.hypot(*delta))
        radius = float(np.sqrt(distance**2 - plane.tangential**2))
        if not (plane.radius_min - max_extrapolation
                <= radius <= plane.radius_max + max_extrapolation):
            raise SystemExit(
                f'layout point {spot_mm} mm (level {level}) is too far '
                f'outside the calibrated annulus '
                f'[{plane.radius_min:.3f}, {plane.radius_max:.3f}] m')
        azimuth = float(np.arctan2(delta[1], delta[0])
                        - np.arctan2(plane.tangential, radius))
        q1 = (azimuth - plane.azimuth_offset + np.pi) % (2 * np.pi) - np.pi
        q1 /= plane.shoulder_scale
        joints = np.array([
            q1,
            interp_extrapolate(radius, plane.q2),
            interp_extrapolate(radius, plane.q3),
        ])
        joints[1] -= LIFT_RADIANS_PER_METRE * height
        return joints

    OPEN, GRIP = 0.0, close_delta
    waypoints = []

    def add(arm: np.ndarray, gripper: float, duration: float):
        waypoints.append((np.append(arm, gripper), duration))

    def move_cube(source_mm, source_level: int, target_mm, target_level: int):
        """One full pick-and-place: travel is always at travel_height.

        The loaded transfer runs in two legs: rotate at the SOURCE radius to
        the target azimuth, then move radially. A direct joint-space line
        shrinks the radius mid-swing and drags the carried cube through
        stacks standing at intermediate radii (cube 1's transfer knocked
        over the 2+3 pair on hardware).
        """
        pick = posture(source_mm, source_level * cube, source_level)
        pick_up = posture(source_mm, source_level * cube + travel_h, source_level)
        place = posture(target_mm, target_level * cube + place_h, target_level)
        # Clearance height around the TARGET stack: the claw fingers reach
        # ~one cube below the fork, so both the loaded approach and the
        # empty retreat must happen a full cube above the stack top --
        # sweeping sideways at the plain travel height clips the top cube.
        clear_h = (target_level + 1) * cube + travel_h
        swing = posture(source_mm, clear_h, source_level)
        approach = posture(target_mm, clear_h, target_level)
        swing[0] = approach[0]            # target azimuth, source radius
        add(pick_up, OPEN, t_travel)      # travel above the cube
        add(pick, OPEN, t_vert)           # descend
        add(pick, GRIP, t_grip)           # stall-grasp
        add(pick_up, GRIP, t_vert)        # lift
        add(swing, GRIP, t_travel * 0.6)  # rotate at source radius, clear height
        add(approach, GRIP, t_travel * 0.6)  # move radially above the stack
        add(place, GRIP, t_vert)          # descend to the set-down height
        add(place, OPEN, t_grip)          # release
        add(approach, OPEN, t_vert)       # retreat STRAIGHT UP to clear height
    cube1, pair = layout['cube1'], layout['pair']
    park, goal = layout['park'], layout['goal']

    # Start the file at the first travel posture; the node bridges from the
    # homed pose to this point at runtime.
    add(posture(cube1, travel_h), OPEN, 0.5)

    move_cube(cube1, 0, goal, 0)   # cube 1 -> tower bottom
    move_cube(pair, 1, park, 0)    # cube 3 (top of the pair) -> park
    move_cube(pair, 0, goal, 1)    # cube 2 -> tower middle
    move_cube(park, 0, goal, 2)    # cube 3 -> tower top

    points = concatenate_segments(waypoints)
    output = PACKAGE / 'data' / 'task1_trajectory.csv'
    write_csv(output, JOINT_NAMES, points)
    print(f'{len(points)} points, {points[-1].time:.1f} s total -> {output}')
    for name, spot in (('cube1', cube1), ('pair', pair), ('park', park),
                       ('goal', goal)):
        sol = plane.solve(spot[0] / 1000.0, spot[1] / 1000.0)
        print(f'  {name}: {spot} mm -> radius {sol.radius:.4f} m, '
              f'q1 {sol.joints[0]:+.3f}')


if __name__ == '__main__':
    main()
