#!/usr/bin/env python3
"""Fit the empirical polar calibration from jog.py measurements.

Model (see rascl_wp3_ss26_group2/polar.py): every calibration point was
collected with the fork at physical cube height. On that plane

    plate_xy = origin + R(q1 + b) @ [radius(posture), tangential]

with one radius per unique (q2, q3) posture and a shared tangential fork
offset. The URDF plays no role, so its (verified, centimetre-level) geometry
errors cannot leak in, and commanded postures are always physically-collected
cube-height postures.

Collect points over several postures (near to far) and several shoulder
angles. Postures must form ONE consistent branch: q2 and q3 monotone versus
radius. The tool warns when the fitted table is not monotone.

Usage (inside the container):
    python3 /root/ws/tools/fit_polar.py [csv_path] [--skip=i,j]
"""

import sys

import numpy as np
from scipy.optimize import least_squares

CSV_PATH = '/root/ws/calib_points.csv'


def load_points(path):
    joints, measured = [], []
    for number, line in enumerate(open(path), start=1):
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        fields = line.split(',')
        if len(fields) != 5:
            print(f'  !! line {number}: expected 5 fields -- skipped')
            continue
        values = [float(v) for v in fields]
        joints.append(values[:3])
        measured.append([values[3] / 1000.0, values[4] / 1000.0])
    return np.array(joints), np.array(measured)


def main():
    positional = [a for a in sys.argv[1:] if not a.startswith('--')]
    skip = set()
    for arg in sys.argv[1:]:
        if arg.startswith('--skip='):
            skip = {int(v) for v in arg.split('=', 1)[1].split(',')}
    csv_path = positional[0] if positional else CSV_PATH

    joints, measured = load_points(csv_path)
    if skip:
        keep = [i for i in range(len(joints)) if i not in skip]
        print(f'skipping point(s) {sorted(skip)} on request')
        joints, measured = joints[keep], measured[keep]
    print(f'loaded {len(joints)} calibration points from {csv_path}')

    postures, posture_index = [], []
    for q in joints:
        key = (round(q[1], 4), round(q[2], 4))
        if key not in postures:
            postures.append(key)
        posture_index.append(postures.index(key))
    n_postures = len(postures)
    print(f'{n_postures} unique (q2, q3) postures')
    if len(joints) < n_postures + 2:
        print('  !! very few redundant points; residuals will underestimate error')

    def residuals(params):
        ox, oy, b, tangential, scale = params[:5]
        radii = params[5:]
        out = []
        for q, m, index in zip(joints, measured, posture_index):
            # The shoulder transmission differs from the configured
            # counts_per_rev by a constant factor (5:4 as built), so the
            # physical azimuth is scale * q1 + b.
            phi = scale * q[0] + b
            rotation = np.array([[np.cos(phi), -np.sin(phi)],
                                 [np.sin(phi), np.cos(phi)]])
            predicted = np.array([ox, oy]) + rotation @ np.array(
                [radii[index], tangential])
            out.extend(predicted - m)
        return np.array(out)

    best = None
    for b0 in (0.0, np.pi / 2, np.pi, -np.pi / 2):
        for t0 in (0.0, 0.05, -0.05):
            attempt = least_squares(
                residuals, [0.0, 0.0, b0, t0, 1.25] + [0.25] * n_postures,
                method='lm')
            if best is None or attempt.cost < best.cost:
                best = attempt

    ox, oy, b, tangential, scale = best.x[:5]
    radii = best.x[5:]
    # Normalise to positive radii (flip the azimuth offset by pi if needed).
    if np.mean(radii) < 0.0:
        radii, tangential = -radii, -tangential
        b += np.pi
    b = (b + np.pi) % (2.0 * np.pi) - np.pi

    errors = np.linalg.norm(residuals(best.x).reshape(-1, 2), axis=1)

    print('\n--- per-point residual ---')
    for index, (q, m, err) in enumerate(zip(joints, measured, errors)):
        flag = '' if err < 0.008 else '   <-- outlier?'
        print(f'  [{index}] q=({q[0]:+.4f}, {q[1]:+.4f}, {q[2]:+.4f})  '
              f'measured=({m[0]:+.4f}, {m[1]:+.4f})  err={err * 1000:5.1f} mm{flag}')
    rms = float(np.sqrt((errors ** 2).mean()))
    print(f'\nfit: RMS {rms * 1000:.1f} mm, max {errors.max() * 1000:.1f} mm')
    print(f'origin = ({ox * 1000:+.1f}, {oy * 1000:+.1f}) mm, '
          f'azimuth offset = {np.degrees(b):+.2f} deg, '
          f'tangential = {tangential * 1000:+.1f} mm, '
          f'shoulder scale = {scale:.5f}')

    order = np.argsort(radii)
    table = [(radii[i], *postures[i]) for i in order]
    q2_column = [row[1] for row in table]
    q3_column = [row[2] for row in table]
    if not (np.all(np.diff(q3_column) >= -1e-9) or
            np.all(np.diff(q3_column) <= 1e-9)):
        print('\n  !! posture table is NOT monotone in q3 versus radius:')
        print('     a same-radius alternative branch is mixed in. Exclude it')
        print('     from the node table (keep one consistent branch).')

    print('\n--- paste into config/wp3.yaml (wp3_tsk2) ---')
    print(f'    polar_origin_x: {ox:.4f}')
    print(f'    polar_origin_y: {oy:.4f}')
    print(f'    polar_azimuth_offset: {b:.6f}   # rad ({np.degrees(b):+.2f} deg)')
    print(f'    polar_tangential: {tangential:.4f}')
    print(f'    polar_shoulder_scale: {scale:.5f}')
    print(f'    polar_table_radius: [{", ".join(f"{row[0]:.4f}" for row in table)}]')
    print(f'    polar_table_q2: [{", ".join(f"{v:.4f}" for v in q2_column)}]')
    print(f'    polar_table_q3: [{", ".join(f"{v:.4f}" for v in q3_column)}]')


if __name__ == '__main__':
    main()
