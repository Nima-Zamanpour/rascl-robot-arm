import csv
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from rascl_simulation import arm_model
from rascl_simulation.arm_model import CUBE_SIZE
from rascl_simulation.physics import ArmSimulation
from rascl_simulation.rehearsal import rehearse
from rascl_wp3_ss26_group2.trajectory import read_csv

ROOT = Path(__file__).resolve().parents[3]
URDF = ROOT / 'src/rascl_description/urdf/rasclOnlyBaseShoulder.urdf'
TRAJECTORY = ROOT / 'src/rascl_simulation/data/sim_task1_trajectory.csv'
LAYOUT = ROOT / 'src/rascl_wp3_ss26_group2/data/task1_layout.yaml'
STACKS = [(-0.22, 0.12, 1), (-0.03, 0.17, 2)]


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


def test_fingers_are_symmetric_and_match_their_collision_shapes(urdf_joints):
    centre = float(urdf_joints['gripper_shaft_joint'].find('origin').get('xyz').split()[2])
    for name in ('gripper_fork1_joint', 'gripper_fork2_joint'):
        assert float(urdf_joints[name].find('origin').get('xyz').split()[2]) == centre
    for name in ('gripper_fork1', 'gripper_fork2'):
        link = ET.parse(URDF).getroot().find(f"link[@name='{name}']")
        assert (link.find('visual/origin').get('xyz')
                == link.find('collision/origin').get('xyz'))


def test_gripper_stalls_at_the_closed_stop_and_on_a_cube():
    simulation = ArmSimulation([])
    simulation.command[3] = 1300.0
    simulation.step(2.0)
    # Started 800 rad from closed, so the stop is reached long before 1300.
    assert simulation.motor_positions[3] == pytest.approx(800.0, abs=10.0)

    x, y, _ = arm_model.grasp_position((0.0, 0.6, -0.6))
    start = arm_model.solve((x, y, CUBE_SIZE / 2), (0.0, 0.6, -0.6))
    simulation = ArmSimulation([(x, y, 1)], start=start)
    simulation.command[3] = 420.0
    simulation.step(2.0)
    assert simulation.opening == pytest.approx(CUBE_SIZE, abs=0.001)
    assert {('cube1', 'finger1'), ('cube1', 'finger2')} <= simulation.contacts()


def test_trajectory_builds_the_tower_without_collisions():
    result = rehearse(read_csv(TRAJECTORY)[1], STACKS)
    assert result.collisions == []
    # Cube 1 at the bottom, 2 in the middle, 3 on top, all lying flat.
    for level, name in enumerate(('cube1', 'cube2', 'cube3')):
        np.testing.assert_allclose(
            result.cubes[name], (0.1, 0.07, (level + 0.5) * CUBE_SIZE), atol=0.003)
        assert result.tilt[name] < np.radians(1.0)
    assert not any(part.startswith('finger') for pair in result.touching for part in pair)


def test_rehearsal_notices_a_cube_carried_too_low(monkeypatch):
    spec = importlib.util.spec_from_file_location(
        'planner', ROOT / 'tools/generate_sim_task1.py')
    planner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(planner)
    monkeypatch.setattr(planner, 'CARRY_CLEARANCE', -0.05)
    points, _ = planner.plan(
        yaml.safe_load(LAYOUT.read_text(encoding='utf-8')), [np.zeros(2)] * 4)
    collisions = rehearse(points, STACKS).collisions
    assert ('cube1', 'cube3') in [collision[1:] for collision in collisions]
