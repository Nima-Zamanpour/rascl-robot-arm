"""Offline-friendly minimum-jerk joint trajectories."""

from dataclasses import dataclass
import csv
from pathlib import Path
from typing import Iterable

import numpy as np


@dataclass(frozen=True)
class TrajectoryPoint:
    time: float
    positions: np.ndarray
    velocities: np.ndarray
    accelerations: np.ndarray


def _profile(s: float) -> tuple[float, float, float]:
    position = 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5
    velocity = 30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4
    acceleration = 60.0 * s - 180.0 * s**2 + 120.0 * s**3
    return position, velocity, acceleration


def minimum_jerk_segment(
    start: Iterable[float],
    goal: Iterable[float],
    duration: float,
    period: float = 0.01,
) -> list[TrajectoryPoint]:
    """Generate a quintic segment with zero endpoint velocity and acceleration."""
    if duration <= 0.0 or period <= 0.0:
        raise ValueError('duration and period must be positive')
    start_values = np.asarray(tuple(start), dtype=float)
    goal_values = np.asarray(tuple(goal), dtype=float)
    if start_values.shape != goal_values.shape:
        raise ValueError('start and goal must have equal dimensions')
    if start_values.ndim != 1:
        raise ValueError('joint positions must be one-dimensional')

    times = np.arange(0.0, duration, period)
    times = np.append(times, duration)
    displacement = goal_values - start_values
    points = []
    for time in times:
        s = min(1.0, time / duration)
        position, velocity, acceleration = _profile(s)
        points.append(TrajectoryPoint(
            float(time),
            start_values + displacement * position,
            displacement * velocity / duration,
            displacement * acceleration / duration**2,
        ))
    return points


def concatenate_segments(
    waypoints: Iterable[tuple[Iterable[float], float]], period: float = 0.01
) -> list[TrajectoryPoint]:
    """Build a continuous trajectory from (joint_goal, duration) waypoints."""
    entries = list(waypoints)
    if not entries:
        return []
    current = np.asarray(tuple(entries[0][0]), dtype=float)
    result = [TrajectoryPoint(0.0, current.copy(), np.zeros_like(current), np.zeros_like(current))]
    elapsed = 0.0
    for goal, duration in entries:
        segment = minimum_jerk_segment(current, goal, duration, period)
        for point in segment[1:]:
            result.append(TrajectoryPoint(
                elapsed + point.time, point.positions, point.velocities, point.accelerations
            ))
        elapsed += duration
        current = np.asarray(tuple(goal), dtype=float)
    return result


def write_csv(path: str | Path, joint_names: Iterable[str], points: Iterable[TrajectoryPoint]) -> None:
    names = tuple(joint_names)
    point_list = list(points)
    if any(point.positions.shape != (len(names),) for point in point_list):
        raise ValueError('trajectory point dimension does not match joint names')
    with Path(path).open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['time_from_start', *names])
        for point in point_list:
            writer.writerow([f'{point.time:.6f}', *(f'{value:.9f}' for value in point.positions)])


def read_csv(path: str | Path) -> tuple[tuple[str, ...], list[TrajectoryPoint]]:
    """Read a trajectory file and recover its velocities and accelerations.

    The file stores positions only. Sending zero velocities instead would ask
    the trajectory controller to stop at every waypoint, so the derivatives are
    reconstructed with central differences.
    """
    times = []
    rows = []
    with Path(path).open(newline='') as stream:
        reader = csv.reader(stream)
        header = tuple(next(reader, ()))
        if not header or header[0] != 'time_from_start':
            raise ValueError('trajectory CSV must start with time_from_start')
        names = header[1:]
        for row in reader:
            time = float(row[0])
            if times and time <= times[-1]:
                raise ValueError('trajectory timestamps must be strictly increasing')
            if len(row) != len(header):
                raise ValueError('trajectory row dimension does not match header')
            times.append(time)
            rows.append([float(value) for value in row[1:]])
    if len(times) < 2:
        raise ValueError('trajectory needs at least two points')

    positions = np.asarray(rows, dtype=float)
    velocities = np.gradient(positions, times, axis=0)
    # Every trajectory starts and ends at rest.
    velocities[0] = 0.0
    velocities[-1] = 0.0
    accelerations = np.gradient(velocities, times, axis=0)
    points = [
        TrajectoryPoint(*values)
        for values in zip(times, positions, velocities, accelerations)
    ]
    return names, points
