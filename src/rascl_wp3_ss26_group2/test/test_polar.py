import csv
from pathlib import Path

import numpy as np
import pytest
import yaml

from rascl_wp3_ss26_group2.polar import PolarPlane

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]


@pytest.fixture(scope='module')
def params():
    text = (PACKAGE / 'config' / 'wp3.yaml').read_text(encoding='utf-8')
    return yaml.safe_load(text)['wp3_tsk2']['ros__parameters']


@pytest.fixture(scope='module')
def plane(params):
    return PolarPlane(
        params['polar_origin_x'], params['polar_origin_y'],
        params['polar_azimuth_offset'], params['polar_tangential'],
        params['polar_table_radius'], params['polar_table_q2'],
        params['polar_table_q3'], shoulder_scale=params['polar_shoulder_scale'])


def test_measured_squares_are_reproduced(plane):
    """Solving a measured square must give back the recorded shoulder angle."""
    with (ROOT / 'calib_points.csv').open(newline='') as stream:
        rows = [[float(value) for value in row] for row in csv.reader(stream)]
    for q1, _, _, x_mm, y_mm in rows[6:]:  # the first six predate the homing fix
        solution = plane.solve(x_mm / 1000.0, y_mm / 1000.0)
        assert solution is not None, (x_mm, y_mm)
        assert solution.joints[0] == pytest.approx(q1, abs=0.03)


def test_forward_inverts_solve(plane):
    for x, y in ((-0.03, 0.17), (0.11, 0.15), (-0.16, 0.16)):
        np.testing.assert_allclose(plane.forward(plane.solve(x, y).joints), (x, y), atol=1e-4)


def test_points_outside_the_annulus_are_rejected(plane):
    assert plane.solve(0.0, 0.05) is None
    assert plane.solve(0.0, 0.40) is None


def test_drop_off_goal_is_reachable(plane, params):
    assert plane.solve(params['goal_x'], params['goal_y']) is not None
