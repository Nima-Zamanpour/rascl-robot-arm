#!/usr/bin/env python3
"""Fit the base-frame calibration AND the body-frame fork offset.

Reads the CSV written by tools/jog.py (`q1,q2,q3,x_mm,y_mm` per line) and
solves the full calibration model used by kinematics.py:

    tool_urdf = R_frame(q) @ l + p_frame(q)      # fork tip, body-frame lever l
    xy_plate  = R(theta) @ tool_urdf[:2] + t     # plane rigid transform

Six parameters: theta, t (2), l (3). The body-frame lever is essential: the
fork tip sweeps a larger arc than gripper_base, so a world-frame constant
offset (the old model) under-predicts XY motion by the lever ratio.

Needs >= 4 well-spread points (6 unknowns / 2 eq per point); 8 recommended.
Vary shoulder angle AND radius; include two points with a visibly different
arm configuration (upperarm high + lowerarm bent) at the same plate position
so the vertical lever component becomes observable.

Usage (inside the container):
    python3 /root/ws/tools/fit_calibration.py [csv_path]
"""

import os
import sys

import numpy as np
import pinocchio as pin
from scipy.optimize import least_squares

CONFIG = '/root/ws/src/rascl_wp3_ss26_group2/config/wp3.yaml'
CSV_PATH = '/root/ws/calib_points.csv'
URDF_FALLBACK = '/root/ws/src/rascl_description/urdf/rasclOnlyBaseShoulder.urdf'
ARM_JOINTS = ('shoulder_joint', 'upperarm_joint', 'lowerarm_joint')
TOOL_FRAME = 'gripper_base'


def load_points(path):
    joints, measured = [], []
    for number, line in enumerate(open(path), start=1):
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        fields = line.split(',')
        if len(fields) != 5:
            print(f'  !! line {number}: expected 5 fields, got {len(fields)} -- skipped')
            continue
        try:
            values = [float(v) for v in fields]
        except ValueError:
            print(f'  !! line {number}: non-numeric field -- skipped')
            continue
        joints.append(values[:3])
        measured.append([values[3] / 1000.0, values[4] / 1000.0])  # mm -> m
    return np.array(joints, dtype=float), np.array(measured, dtype=float)


def frame_placements(urdf, joints):
    """Rotation matrices and translations of the tool frame for each pose."""
    model = pin.buildModelFromUrdf(urdf)
    data = model.createData()
    frame_id = model.getFrameId(TOOL_FRAME)
    q_indices = [model.joints[model.getJointId(n)].idx_q for n in ARM_JOINTS]
    rotations, translations = [], []
    for q_arm in joints:
        q = pin.neutral(model)
        for idx, value in zip(q_indices, q_arm):
            q[idx] = value
        pin.framesForwardKinematics(model, data, q)
        placement = data.oMf[frame_id]
        rotations.append(placement.rotation.copy())
        translations.append(placement.translation.copy())
    return np.array(rotations), np.array(translations)


def residuals(params, rotations, translations, measured):
    theta, tx, ty, lx, ly, lz = params
    lever = np.array([lx, ly, lz])
    plane = np.array([[np.cos(theta), -np.sin(theta)],
                      [np.sin(theta), np.cos(theta)]])
    tool = rotations @ lever + translations          # (N, 3)
    predicted = tool[:, :2] @ plane.T + np.array([tx, ty])
    xy_residuals = (predicted - measured).ravel()
    # All calibration points are collected at the SAME physical height (cube
    # seated in the fork on the plate). This constraint is what pins down the
    # vertical lever component, which XY data alone cannot observe -- without
    # it the model z varies by >10 cm between poses and IK descends unsafely.
    z_residuals = tool[:, 2] - tool[:, 2].mean()
    return np.concatenate([xy_residuals, z_residuals])


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    skip = set()
    for arg in sys.argv[1:]:
        if arg.startswith('--skip='):
            skip = {int(v) for v in arg.split('=', 1)[1].split(',')}
    csv_path = args[0] if args else CSV_PATH

    import yaml
    parameters = yaml.safe_load(open(CONFIG))['wp3_tsk2']['ros__parameters']
    urdf = parameters['urdf_path']
    if not os.path.exists(urdf):
        print(f'urdf_path {urdf} not found, falling back to {URDF_FALLBACK}')
        urdf = URDF_FALLBACK

    joints, measured = load_points(csv_path)
    if skip:
        keep = [i for i in range(len(joints)) if i not in skip]
        print(f'skipping point(s) {sorted(skip)} on request')
        joints, measured = joints[keep], measured[keep]
    print(f'loaded {len(joints)} calibration points from {csv_path}')
    if len(joints) < 4:
        print('Need at least 4 points for the 6-parameter fit (8 recommended).')
        if len(joints) < 3:
            sys.exit(1)
        print('Continuing with a degenerate fit -- collect more points!')

    rotations, translations = frame_placements(urdf, joints)

    # The lever direction in the gripper_base frame is NOT knowable a priori:
    # the gripper shaft winds through hundreds of radians, so the URDF's
    # neutral-pose fork direction says nothing about the real one. It is
    # constant during collection (the gripper is not actuated between points),
    # so fit it fully free with a multi-start search over rotations and lever
    # directions to avoid local minima.
    best = None
    for theta0 in (0.0, np.pi / 2, -np.pi / 2, np.pi):
        for lever0 in ((0.05, 0.05, -0.05), (-0.2, 0.0, 0.0), (0.2, 0.0, 0.0),
                       (0.0, 0.2, 0.0), (0.0, -0.2, 0.0), (0.0, 0.0, -0.15)):
            attempt = least_squares(
                residuals, np.array([theta0, 0.0, 0.0, *lever0]),
                args=(rotations, translations, measured), method='lm'
            )
            if best is None or attempt.cost < best.cost:
                best = attempt
    solution = best
    theta, tx, ty, lx, ly, lz = solution.x
    all_residuals = residuals(solution.x, rotations, translations, measured)
    n_points = len(measured)
    errors = np.linalg.norm(all_residuals[:2 * n_points].reshape(-1, 2), axis=1)
    z_errors = all_residuals[2 * n_points:]

    print('\n--- per-point residual ---')
    for index, (q, target, error) in enumerate(zip(joints, measured, errors)):
        flag = '' if error < 0.005 else '   <-- outlier?'
        print(f'  [{index}] q=({q[0]:+.4f}, {q[1]:+.4f}, {q[2]:+.4f})  '
              f'measured=({target[0]:+.4f}, {target[1]:+.4f})  '
              f'err={error * 1000:6.1f} mm{flag}')

    rms = float(np.sqrt((errors ** 2).mean()))
    print(f'\nfit: rotation {np.degrees(theta):+.2f} deg, '
          f'RMS {rms * 1000:.1f} mm, max {errors.max() * 1000:.1f} mm')
    print(f'body-frame fork lever l = ({lx:+.4f}, {ly:+.4f}, {lz:+.4f}) m, '
          f'|l| = {np.linalg.norm([lx, ly, lz]):.4f} m')
    if len(joints) >= 5 and rms > 0.008:
        print('  !! RMS above 8 mm with a redundant point set: check for a')
        print('     mis-measured point, inconsistent height, or wrong grid origin.')

    lever = np.array([lx, ly, lz])
    tool_z = (rotations @ lever + translations)[:, 2]
    world_z = float(parameters.get('world_offset_z', 0.0))
    print(f'\ntool z (URDF) across points: mean {tool_z.mean():+.4f} m, '
          f'spread {(tool_z.max() - tool_z.min()) * 1000:.1f} mm '
          f'(should be small: equal-height constraint is part of the fit)')
    print(f'per-point z deviation from mean: {np.round(z_errors * 1000, 1)} mm')
    print(f'suggested pickup_z (with current world_offset_z {world_z:+.4f}): '
          f'{tool_z.mean() + world_z:+.4f}')

    print('\n--- paste into config/wp3.yaml (wp3_tsk2) ---')
    print(f'    world_offset_x: {tx:.6f}')
    print(f'    world_offset_y: {ty:.6f}')
    print(f'    tool_offset_x: {lx:.6f}')
    print(f'    tool_offset_y: {ly:.6f}')
    print(f'    tool_offset_z: {lz:.6f}')
    print(f'    xy_transform_xx: {np.cos(theta):.6f}')
    print(f'    xy_transform_xy: {-np.sin(theta):.6f}')
    print(f'    xy_transform_yx: {np.sin(theta):.6f}')
    print(f'    xy_transform_yy: {np.cos(theta):.6f}')
    print('\nworld_offset_z is unchanged; update pickup_z to the suggested value.')


if __name__ == '__main__':
    main()
