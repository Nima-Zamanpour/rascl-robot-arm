"""Rigid-body simulation of the arm, the gripper and the cubes with MuJoCo.

Link positions come from the URDF. Collision shapes are simple boxes and
cylinders with the size of the real parts, so no mesh files are needed.

Masses, friction and grip force were not measured on the robot. They are
plausible values, collected here so they are easy to change.
"""

from dataclasses import dataclass
import math

import mujoco
import numpy as np

from .arm_model import (
    CUBE_SIZE, MIN_OPENING, ORIGINS, finger_opening, model_to_motor, motor_to_model,
    shaft_position)
from . import camera

TIMESTEP = 0.001
CUBE_MASS = 0.05          # kg
GRIP_FORCE = 15.0         # N, motor force limit
FINGER_FRICTION = 0.8
CUBE_FRICTION = 0.5
CUBE_COLOURS = ((0.15, 0.49, 0.88), (0.96, 0.45, 0.19), (0.0, 0.72, 0.58))

ARM_JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')

# Only needed for the camera: the printed plate, drawn just above the table.
_PLATE_MATERIAL = """<asset>
    <texture name="plate" type="2d" file="plate.png"/>
    <material name="plate" texture="plate"/>
  </asset>"""
_PLATE = """<geom name="print" class="visual" type="plane" material="plate"
          pos="{} {} 0.0002" size="{} {} 0.01"/>"""

_MODEL = """
<mujoco model="rascl">
  <compiler angle="radian" eulerseq="XYZ" autolimits="true"/>
  <option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <geom friction="{cube_friction} 0.005 0.0001" solref="0.003 1" solimp="0.95 0.99 0.0002"/>
    <default class="arm">
      <geom contype="1" conaffinity="2" mass="0.3"/>
      <joint armature="0.05"/>
      <position kp="3000" dampratio="1"/>
    </default>
    <default class="finger">
      <geom contype="1" conaffinity="2" mass="0.02" condim="4"
            friction="{finger_friction} 0.01 0.0001" priority="1"/>
      <joint type="slide" axis="0 0 1" range="0 0.015" armature="0.05" damping="5"
             solreflimit="0.003 1" solimplimit="0.95 0.99 0.0002"/>
    </default>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="2" mass="0"/>
    </default>
    <default class="cube">
      <geom type="box" size="{half} {half} {half}" mass="{cube_mass}" contype="2"
            conaffinity="3" condim="4"/>
    </default>
  </default>
  {plate_material}
  <visual>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.35 0.35 0.35" specular="0 0 0"/>
    <map znear="0.02"/>
  </visual>
  <worldbody>
    <light pos="0 0.3 1" diffuse="0.4 0.4 0.4" specular="0 0 0" castshadow="false"/>
    {plate}
    <geom name="plate" type="plane" size="0.5 0.5 0.01" contype="2" conaffinity="3"/>
    <geom name="base" class="arm" type="cylinder" size="0.08 0.0285" pos="0 0 0.0285"/>
    <body name="shoulder" {shoulder_joint} gravcomp="1">
      <joint name="shoulder_joint" class="arm" axis="0 0 1"/>
      <geom name="shoulder" class="arm" type="cylinder" size="0.06 0.045" pos="0 0 0.045"/>
      <body name="upperarm" {upperarm_joint} gravcomp="1">
        <joint name="upperarm_joint" class="arm" axis="0 0 1"/>
        <geom name="upperarm_1" class="arm" type="capsule" size="0.022"
              fromto="0 0 0.02 0.09 0.08 0.02"/>
        <geom name="upperarm_2" class="arm" type="capsule" size="0.022"
              fromto="0.09 0.08 0.02 0.17 0.08 0.02"/>
        <body name="lowerarm" {lowerarm_joint} gravcomp="1">
          <joint name="lowerarm_joint" class="arm" axis="0 0 1"/>
          <geom name="lowerarm" class="arm" type="box" pos="0.05 0 0.018"
                size="0.05 0.025 0.035"/>
          <body name="gripper_base" {gripper_base_joint} gravcomp="1">
            <geom name="gripper_base" class="arm" type="box" pos="0 0.0374 0.025"
                  size="0.03 0.014 0.05"/>
            <geom class="visual" type="box" pos="{camera_mount}" size="0.012 0.008 0.014"
                  rgba="0.1 0.1 0.12 1"/>
            <camera name="arm_camera" pos="{camera_position}" xyaxes="{camera_axes}"
                    fovy="{camera_fovy}"/>
            <body name="finger1" pos="0 0.05 0.025" gravcomp="1">
              <joint name="finger1" class="finger"/>
              <geom name="finger1" class="finger" type="box" pos="0 0.04405 0.0245"
                    size="0.0049 0.02235 0.009"/>
            </body>
            <body name="finger2" pos="0 0.05 0.025" euler="0 3.14159265 0" gravcomp="1">
              <joint name="finger2" class="finger"/>
              <geom name="finger2" class="finger" type="box" pos="0 0.04405 0.0245"
                    size="0.0049 0.02235 0.009"/>
            </body>
          </body>
        </body>
      </body>
    </body>
    {cubes}
  </worldbody>
  <equality>
    <!-- One crank drives both fingers, so they always move together. -->
    <joint joint1="finger2" joint2="finger1" polycoef="0 1 0 0 0" solref="0.002 1"/>
  </equality>
  <actuator>
    <position class="arm" joint="shoulder_joint"/>
    <position class="arm" joint="upperarm_joint"/>
    <position class="arm" joint="lowerarm_joint"/>
    <position joint="finger1" kp="40000" kv="200" forcerange="-{grip} {grip}"/>
  </actuator>
</mujoco>
"""


def _build(stacks, plate):
    def placement(name):
        xyz, (roll, pitch, yaw) = ORIGINS[name]
        half = np.array([roll, pitch, yaw]) / 2.0
        (cr, cp, cy), (sr, sp, sy) = np.cos(half), np.sin(half)
        quat = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)
        return 'pos="{} {} {}" quat="{} {} {} {}"'.format(*xyz, *quat)

    cubes = []
    for x, y, count, *yaw in stacks:
        for level in range(int(count)):
            red, green, blue = CUBE_COLOURS[len(cubes) % len(CUBE_COLOURS)]
            name = f'cube{len(cubes) + 1}'
            cubes.append(
                f'<body name="{name}" pos="{x} {y} {(level + 0.5) * CUBE_SIZE}" '
                f'euler="0 0 {yaw[0] if yaw else math.atan2(y, x)}"><freejoint/>'
                f'<geom name="{name}" class="cube" rgba="{red} {green} {blue} 1"/></body>')
    x, y, z = camera.POSITION
    return _MODEL.format(
        plate_material=_PLATE_MATERIAL if plate else '',
        plate=_PLATE.format(*plate.centre, *(side / 2.0 for side in plate.size)) if plate else '',
        camera_position=f'{x} {y} {z}', camera_mount=f'{x} {y - 0.009} {z}',
        camera_axes='{} {} {} {} {} {}'.format(*camera.RIGHT, *camera.UP),
        camera_fovy=camera.FIELD_OF_VIEW,
        timestep=TIMESTEP, half=CUBE_SIZE / 2.0, cube_mass=CUBE_MASS, grip=GRIP_FORCE,
        cube_friction=CUBE_FRICTION, finger_friction=FINGER_FRICTION,
        cubes='\n    '.join(cubes), **{name: placement(name) for name in ORIGINS})


@dataclass
class Plate:
    """A printed plate for the camera to look at."""

    image: bytes     # PNG file, +x to the right and +y up
    centre: tuple    # metres
    size: tuple


class ArmSimulation:
    """The robot as its drives see it: motor angles in, motor angles out."""

    def __init__(self, stacks, start=(0.0, 0.0, 0.0), start_from_closed: float = 800.0,
                 plate: Plate | None = None):
        """``stacks`` lists (x, y, number of cubes[, yaw]), in metres and radians."""
        self.model = mujoco.MjModel.from_xml_string(
            _build(stacks, plate), {'plate.png': plate.image} if plate else {})
        self.data = mujoco.MjData(self.model)
        self.start_from_closed = start_from_closed
        self.cubes = [name for name in (
            self.model.body(i).name for i in range(self.model.nbody)) if name.startswith('cube')]
        self.command = np.array([*start, 0.0], dtype=float)
        for name, angle in zip(ARM_JOINTS, motor_to_model(start)):
            self.data.joint(name).qpos = angle
        for name in ('finger1', 'finger2'):
            self.data.joint(name).qpos = (finger_opening(start_from_closed) - MIN_OPENING) / 2.0
        mujoco.mj_forward(self.model, self.data)

    def step(self, seconds: float):
        """Advance the simulation with the current motor command."""
        self.data.ctrl[:3] = motor_to_model(self.command[:3])
        opening = finger_opening(self.start_from_closed - self.command[3])
        self.data.ctrl[3] = (opening - MIN_OPENING) / 2.0
        mujoco.mj_step(self.model, self.data, nstep=max(1, round(seconds / TIMESTEP)))

    @property
    def opening(self) -> float:
        return MIN_OPENING + 2.0 * float(self.data.joint('finger1').qpos[0])

    @property
    def model_joints(self) -> np.ndarray:
        """Arm joint angles in the URDF convention."""
        return np.array([self.data.joint(name).qpos[0] for name in ARM_JOINTS])

    @property
    def motor_positions(self) -> np.ndarray:
        """Measured motor angles. The gripper motor counts from its start position."""
        shaft = self.start_from_closed - shaft_position(self.opening)
        return np.append(model_to_motor(self.model_joints), shaft)

    def cube_pose(self, name):
        """Position and quaternion (w, x, y, z) of a cube."""
        body = self.data.body(name)
        return body.xpos.copy(), body.xquat.copy()

    def contacts(self):
        """Pairs of touching parts, as a set of name pairs."""
        pairs = set()
        for contact in self.data.contact[:self.data.ncon]:
            pairs.add(tuple(sorted(self.model.geom(int(g)).name for g in contact.geom)))
        return pairs
