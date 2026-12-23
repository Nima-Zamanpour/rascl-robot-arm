"""Camera, nudging and the complete sorting task in the physics simulation."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest
from rascl_simulation import camera, footprint
from rascl_simulation.arm_model import _transform, gripper_angles, solve
from rascl_simulation.motion import joint_trajectory, polar
from rascl_simulation.nudging import CLOSED, NudgeTable, grip_error, nudge_waypoints
from rascl_simulation.physics import ArmSimulation
from rascl_simulation.sorting import GOALS, MAX_ATTEMPTS, Look, Sorter
from rascl_simulation.trial import run_trial
from rascl_vision import plate
from rascl_vision.detector import Cube

URDF = Path(__file__).resolve().parents[2] / 'rascl_description/urdf/rasclOnlyBaseShoulder.urdf'


def spot(azimuth, radius):
    angle = math.radians(azimuth)
    return radius * math.cos(angle), radius * math.sin(angle)


def test_camera_is_mounted_as_in_the_urdf():
    joint = next(j for j in ET.parse(URDF).getroot().iter('joint')
                 if j.get('name') == 'camera_joint')
    xyz, rpy = ([float(v) for v in joint.find('origin').get(key).split()]
                for key in ('xyz', 'rpy'))
    np.testing.assert_allclose(xyz, camera.POSITION)
    right, down = np.array(camera.RIGHT), -np.array(camera.UP)
    np.testing.assert_allclose(
        _transform(xyz, rpy)[:3, :3],
        np.column_stack([right, down, np.cross(right, down)]), atol=1e-5)


@pytest.mark.parametrize('radius', [0.15, 0.20, 0.25])
@pytest.mark.parametrize('degrees', [-30, -12, 5, 24])
def test_one_nudge_turns_a_cube_almost_square(radius, degrees):
    position = spot(120.0, radius)
    square = gripper_angles(solve((*position, 0.02), (0.4, 0.5, -0.6)))[0]
    turn = math.radians(degrees)
    nudge = NudgeTable().lookup(radius, turn)
    points = joint_trajectory(nudge_waypoints(
        position, 1 if turn > 0 else -1, nudge.offset, nudge.travel), (0.4, 0.0, -1.0))
    simulation = ArmSimulation([(*position, 1, square + turn)], start=points[0].positions[:3],
                               start_from_closed=800.0 - CLOSED)
    for before, after in zip(points, points[1:]):
        simulation.command = np.append(after.positions[:3], 0.0)
        simulation.step(after.time - before.time)
    (x, y, _), (w, qx, qy, z) = simulation.cube_pose('cube1')
    yaw = math.atan2(2 * (w * z + qx * qy), 1 - 2 * (qy * qy + z * z))
    assert abs(grip_error(x, y, yaw)) < math.radians(5.0)


def test_outlines_notice_a_cube_next_to_the_gripper():
    here = np.array([0.0, 0.18])
    opened = footprint.gripper(here, footprint.OPEN_WIDTH)
    assert footprint.overlap(opened, footprint.cube(0.05, 0.18, 0.3))
    assert not footprint.overlap(opened, footprint.cube(0.09, 0.18, 0.3))
    assert not footprint.overlap(
        footprint.gripper(here, footprint.CLOSED_WIDTH), footprint.cube(0.056, 0.18, 0.0))


def test_an_empty_gripper_is_noticed():
    goals = {'blue': plate.square_centre('M2')}
    x, y = spot(120.0, 0.18)
    square = grip_error(x, y, 0.0)
    cube = Cube('blue', x, y, -square, 1.0)
    log = []
    task = Sorter(goals, log.append).run()
    answer, grips = None, 0
    with pytest.raises(StopIteration):
        while True:
            step = task.send(answer)
            if isinstance(step, Look):
                answer = [cube]
            else:
                answer = float(step.points[-1].positions[3])      # nothing stops the fingers
                grips += step.label.startswith('grip')
    assert grips == MAX_ATTEMPTS
    assert log[-1] == 'blue: could not be sorted'


def _camera_works():
    try:
        mujoco.Renderer(mujoco.MjModel.from_xml_string('<mujoco/>'), 8, 8).close()
        return True
    except Exception:
        return False


needs_camera = pytest.mark.skipif(not _camera_works(), reason='no OpenGL for the camera')


@needs_camera
@pytest.mark.parametrize('layout', [
    [(*spot(95.0, 0.20), 1, 0.5), (*spot(130.0, 0.16), 1, 1.2), (*spot(165.0, 0.22), 1, 0.1)],
    # Two cubes side by side: one has to be moved first to make room for the fingers.
    [(*spot(110.0, 0.20), 1, 0.9), (*spot(134.0, 0.20), 1, 0.2), (*spot(170.0, 0.18), 1, 0.7)],
])
def test_cubes_are_sorted_using_only_the_camera(layout):
    result = run_trial(layout)
    assert result.sorted, result.log
    assert result.collisions == []
    assert set(result.seen) == set(GOALS)
    for colour, error in result.errors.items():
        assert result.seen[colour] == pytest.approx(error, abs=0.001)


def test_azimuth_is_continuous_over_the_workspace():
    assert polar((-0.2, -0.02), 0, 0)[0] > math.radians(180.0)
    assert polar((0.2, -0.02), 0, 0)[0] < 0.0
