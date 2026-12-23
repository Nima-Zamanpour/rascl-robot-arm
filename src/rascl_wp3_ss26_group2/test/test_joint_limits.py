"""Joint limits exist in several files and must stay consistent.

The calibration tool once used a different encoder scale than the driver, which
made every stored limit 25 % too wide. These tests pin the relationship.
"""
import inspect
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from rascl_wp3_ss26_group2.polar import PolarPlane
from rascl_wp3_ss26_group2.trajectory import read_csv

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
DRIVER = ROOT / 'src' / 'rascl_hardware_interface'
URDF = ROOT / 'src' / 'rascl_description' / 'urdf' / 'rasclOnlyBaseShoulder.urdf'
JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')


def measured_limits():
    return np.loadtxt(ROOT / 'rascl_calibration.txt')


def urdf_limits():
    root = ET.parse(URDF).getroot()
    limits = {joint.get('name'): joint.find('limit') for joint in root.findall('joint')}
    return np.array([
        [float(limits[name].get('lower')), float(limits[name].get('upper'))] for name in JOINTS])


def header_limits():
    text = (DRIVER / 'include/rascl_hardware_interface/rascl_hardware_interface.hpp').read_text(
        encoding='utf-8')
    values = [
        re.search(rf'limit_{side}_\[4\] = \{{([^}}]*)\}}', text).group(1).split(',')[:3]
        for side in ('min', 'max')]
    return np.array(values, dtype=float).T


def test_limits_stay_inside_the_measured_range():
    measured = measured_limits()
    for limits in (urdf_limits(), header_limits()):
        assert (limits[:, 0] > measured[:, 0]).all()
        assert (limits[:, 1] < measured[:, 1]).all()


def test_all_copies_agree():
    np.testing.assert_allclose(urdf_limits(), header_limits())
    jog = (ROOT / 'tools' / 'jog.py').read_text(encoding='utf-8')
    literal = re.search(r'^LIMITS = (.*)$', jog, re.MULTILINE).group(1)
    np.testing.assert_allclose(eval(literal), urdf_limits())
    defaults = inspect.signature(PolarPlane).parameters
    np.testing.assert_allclose(
        [defaults['q1_min'].default, defaults['q1_max'].default], urdf_limits()[0])


def test_encoder_scale_is_defined_once():
    for source in (DRIVER / 'src').glob('*.cpp'):
        text = source.read_text(encoding='utf-8')
        assert '3211264' not in text and '4014080' not in text, source.name


def test_task1_trajectory_respects_limits():
    _, points = read_csv(PACKAGE / 'data' / 'task1_trajectory.csv')
    arm = np.array([point.positions[:3] for point in points])
    limits = urdf_limits()
    assert (arm.min(axis=0) > limits[:, 0]).all()
    assert (arm.max(axis=0) < limits[:, 1]).all()
