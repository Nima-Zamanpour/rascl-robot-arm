#!/usr/bin/env python3
"""Temporary diagnostic: does wp3.yaml reproduce the poses in its own comments?"""
import sys
import numpy as np
import yaml

sys.path.insert(0, '/root/ws/src/rascl_wp3_ss26_group2/rascl_wp3_ss26_group2')
from kinematics import RobotKinematics

CONFIG = '/root/ws/src/rascl_wp3_ss26_group2/config/wp3.yaml'
p = yaml.safe_load(open(CONFIG))['wp3_tsk2']['ros__parameters']

urdf = p['urdf_path']
print(f'urdf_path from yaml : {urdf}')
import os
if not os.path.exists(urdf):
    fallback = '/root/ws/src/rascl_description/urdf/rasclOnlyBaseShoulder.urdf'
    print(f'  !! not found, falling back to {fallback}')
    urdf = fallback

k = RobotKinematics(
    urdf,
    world_offset=[p['world_offset_x'], p['world_offset_y'], p['world_offset_z']],
    tool_offset=[p['tool_offset_x'], p['tool_offset_y'], p['tool_offset_z']],
    xy_transform=[p['xy_transform_xx'], p['xy_transform_xy'],
                  p['xy_transform_yx'], p['xy_transform_yy']],
)

print()
print('joint limits from URDF (lower / upper):')
for name, lo, hi in zip(('shoulder', 'upperarm', 'lowerarm'), k.lower, k.upper):
    print(f'  {name:9s} {lo:+.4f} .. {hi:+.4f}')

M = k.xy_transform
print()
print(f'xy_transform     = [[{M[0,0]:+.4f}, {M[0,1]:+.4f}], [{M[1,0]:+.4f}, {M[1,1]:+.4f}]]')
print(f'  determinant    = {np.linalg.det(M):+.4f}   (rotation would be +1.0)')
print(f'  M @ M.T        = {np.round(M @ M.T, 4).tolist()}   (rotation would be identity)')
print(f'xy_origin        = {np.round(k.xy_origin, 4)}')

print()
print('--- raw URDF FK (no calibration layer) ---')
raw = RobotKinematics(urdf)
for q in ([0, 0, 0], [0, 0.7, -0.06], [0.5, 0.7, -0.06]):
    print(f'  q={str(q):22s} -> {np.round(raw.forward_position(q), 4)}')

print()
print('--- calibrated FK, vs the values written in the yaml comments ---')
cases = [
    ([0.0, 0.7, -0.06], (0.000, 0.240)),
    ([0.5, 0.7, -0.06], (-0.120, 0.185)),
]
worst = 0.0
for q, expected in cases:
    got = k.forward_position(q)
    err = np.linalg.norm(got[:2] - np.array(expected))
    worst = max(worst, err)
    flag = 'OK ' if err < 1e-3 else 'MISMATCH'
    print(f'  q={str(q):22s} -> xy=({got[0]:+.4f}, {got[1]:+.4f})  '
          f'expected=({expected[0]:+.4f}, {expected[1]:+.4f})  '
          f'err={err:.4f} m  {flag}')

print()
print(f'  q={str([0, 0, 0]):22s} -> {np.round(k.forward_position([0, 0, 0]), 4)}   '
      f'(yaml comment claims physical zero pose = (0.000, 0.185, 0.270))')

print()
print(f'worst XY reproduction error: {worst:.4f} m')
print('VERDICT:', 'yaml is self-consistent' if worst < 1e-3
      else 'yaml parameters do NOT reproduce their own documented poses')