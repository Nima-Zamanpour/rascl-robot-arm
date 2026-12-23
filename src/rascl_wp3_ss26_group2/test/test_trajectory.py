from pathlib import Path

import numpy as np
import pytest

from rascl_wp3_ss26_group2.trajectory import (
    concatenate_segments, minimum_jerk_segment, read_csv, write_csv)

TASK1_CSV = Path(__file__).resolve().parents[1] / 'data' / 'task1_trajectory.csv'


def test_minimum_jerk_endpoints():
    points = minimum_jerk_segment([0.0, 1.0], [1.0, 3.0], 1.0, 0.1)
    np.testing.assert_allclose(points[0].positions, [0.0, 1.0])
    np.testing.assert_allclose(points[-1].positions, [1.0, 3.0])
    for point in (points[0], points[-1]):
        np.testing.assert_allclose(point.velocities, 0.0)
        np.testing.assert_allclose(point.accelerations, 0.0)


def test_csv_round_trip_recovers_velocities(tmp_path):
    """Replaying a file must not command a stop at every waypoint."""
    planned = concatenate_segments([([0.0, 0.5], 0.5), ([1.0, -0.5], 2.0), ([0.2, 0.1], 1.5)])
    path = tmp_path / 'trajectory.csv'
    write_csv(path, ('a', 'b'), planned)
    names, loaded = read_csv(path)

    assert names == ('a', 'b')
    expected = np.array([point.velocities for point in planned])
    actual = np.array([point.velocities for point in loaded])
    assert np.abs(expected).max() > 0.5
    np.testing.assert_allclose(actual, expected, atol=2e-3)


def test_csv_rejects_non_increasing_time(tmp_path):
    path = tmp_path / 'bad.csv'
    path.write_text('time_from_start,a\n0.0,0.0\n0.0,1.0\n')
    with pytest.raises(ValueError):
        read_csv(path)


def test_task1_file_starts_and_ends_at_rest():
    _, points = read_csv(TASK1_CSV)
    assert not points[0].velocities.any()
    assert not points[-1].velocities.any()
    assert sum(point.velocities.any() for point in points) > len(points) / 2
