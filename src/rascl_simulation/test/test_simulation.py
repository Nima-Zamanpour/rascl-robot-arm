import csv
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from rascl_simulation import arm_model
from rascl_simulation.arm_model import CUBE_SIZE
from rascl_simulation.scene import Scene
from rascl_wp3_ss26_group2.trajectory import read_csv

ROOT = Path(__file__).resolve().parents[3]
URDF = ROOT / 'src/rascl_description/urdf/rasclOnlyBaseShoulder.urdf'
TRAJECTORY = ROOT / 'src/rascl_simulation/data/sim_task1_trajectory.csv'


@pytest.fixture(scope='module')
def urdf_joints():
    return {joint.get('name'): joint for joint in ET.parse(URDF).getroot().findall('joint')}


def test_origins_match_the_urdf(urdf_joints):
    for name, (xyz, rpy) in arm_model.ORIGINS.items():
        origin = urdf_joints[name].find('origin')
        np.testing.assert_allclose([float(v) for v in origin.get('xyz').split()], xyz)
        np.testing.assert_allclose([float(v) for v in origin.get('rpy').split()], rpy)


def test_model_matches_the_measured_grasps():
    with (ROOT / 'calib_points.csv').open(newline='') as stream:
        rows = np.array([[float(v) for v in row] for row in csv.reader(stream)][6:])
    grasps = np.array([arm_model.grasp_position(row[:3]) for row in rows])
    error = np.hypot(*(grasps[:, :2] - rows[:, 3:] / 1000.0).T)
    assert np.sqrt(np.mean(error**2)) < 0.006
    np.testing.assert_allclose(grasps[:, 2], CUBE_SIZE / 2, atol=0.008)


def test_solve_inverts_the_model():
    joints = np.array([0.3, 0.5, -0.5])
    target = arm_model.grasp_position(joints)
    np.testing.assert_allclose(arm_model.solve(target, joints + 0.1), joints, atol=1e-4)


def test_trajectory_stays_inside_the_joint_limits(urdf_joints):
    names, points = read_csv(TRAJECTORY)
    values = np.array([point.positions for point in points])
    for name, column in zip(names[:3], values.T):
        limit = urdf_joints[name].find('limit')
        assert float(limit.get('lower')) < column.min()
        assert column.max() < float(limit.get('upper'))


def test_trajectory_builds_the_tower():
    _, points = read_csv(TRAJECTORY)
    scene = Scene([(-0.22, 0.12, 1), (-0.03, 0.17, 2)])
    for point in points:
        opening = arm_model.finger_opening(arm_model.SHAFT_AT_READY - point.positions[3])
        scene.update(arm_model.grasp_position(point.positions[:3]),
                     arm_model.motor_to_model(point.positions[:3])[0], opening)
    assert scene.held is None
    first, second, third = (cube.position for cube in scene.cubes)
    # Cube 1 at the bottom, 2 in the middle, 3 on top.
    for level, position in enumerate((first, second, third)):
        np.testing.assert_allclose(position, (0.1, 0.07, (level + 0.5) * CUBE_SIZE), atol=0.002)
