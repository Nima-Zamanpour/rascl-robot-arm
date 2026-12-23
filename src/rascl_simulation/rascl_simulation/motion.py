"""Turn paths in space into joint trajectories for the simulated arm."""

import math

import numpy as np
from rascl_wp3_ss26_group2.trajectory import TrajectoryPoint, concatenate_segments

from .arm_model import solve


def polar(position, height: float, gripper: float) -> tuple:
    """Waypoint (azimuth, radius, height, gripper) above a point on the plate."""
    # The arm covers azimuths from about -20 to 200 degrees; keep them continuous.
    azimuth = (math.atan2(position[1], position[0]) + math.pi / 2.0) % (2.0 * math.pi)
    return azimuth - math.pi / 2.0, math.hypot(position[0], position[1]), height, gripper


def joint_trajectory(waypoints, joints, period: float = 0.02) -> list:
    """Trajectory through (waypoint, duration) pairs, starting at the first waypoint.

    Moves are minimum-jerk in azimuth, radius and height. ``joints`` is a posture
    near the start. The gripper is relative to the ready opening.
    """
    positions, times = [], []
    for point in concatenate_segments(waypoints, period):
        if times and point.time - times[-1] < 1e-6:
            continue            # rounding can repeat the end of a segment
        azimuth, radius, height, gripper = point.positions
        joints = solve((radius * np.cos(azimuth), radius * np.sin(azimuth), height), joints)
        positions.append(np.append(joints, gripper))
        times.append(point.time)
    velocities = np.gradient(np.array(positions), times, axis=0)
    velocities[0] = velocities[-1] = 0.0
    return [TrajectoryPoint(time, position, velocity, np.zeros(4))
            for time, position, velocity in zip(times, positions, velocities)]
