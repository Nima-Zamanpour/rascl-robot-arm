#!/usr/bin/env python3
"""Diagnostic: compute actual joint angles for key poses."""
import sys
import numpy as np

sys.path.insert(0, '/root/ws/src/rascl_wp3_ss26_group2/rascl_wp3_ss26_group2')
from kinematics import RobotKinematics

URDF = '/root/ws/install/rascl_description/share/rascl_description/urdf/rasclOnlyBaseShoulder.urdf'
k = RobotKinematics(URDF)

print("=" * 60)
print(f"FK at zeros: {np.round(k.forward_position([0, 0, 0]), 4)}")
print("=" * 60)

# The pickup point
pickup_target = np.array([0.15, 0.0, 0.0])
r_pickup = k.inverse_position(pickup_target)
print(f"\nPickup: x=0.15 y=0.0 z=0.0")
print(f"  IK success: {r_pickup.success}, residual: {r_pickup.position_error:.6f}")
print(f"  Joint angles (rad): {np.round(r_pickup.joints, 4)}")
print(f"  FK check: {np.round(k.forward_position(r_pickup.joints), 4)}")

# The configured drop-off goal
goal_target = np.array([0.20, 0.0, 0.05])
r_goal = k.inverse_position(goal_target, seed=r_pickup.joints)
print(f"\nDrop-off goal: x=0.20 y=0.0 z=0.05")
print(f"  IK success: {r_goal.success}, residual: {r_goal.position_error:.6f}")
print(f"  Joint angles (rad): {np.round(r_goal.joints, 4)}")
print(f"  FK check: {np.round(k.forward_position(r_goal.joints), 4)}")

if r_pickup.success and r_goal.success:
    delta = r_goal.joints - r_pickup.joints
    print(f"\nJoint changes (pickup → goal): {np.round(delta, 4)}")
    for i, (j, d) in enumerate(zip(['shoulder', 'upperarm', 'lowerarm'], delta)):
        print(f"  Joint {i} ({j}): {d:.4f} rad = {np.degrees(d):.2f} deg")

# Also try nearby points for z to find easiest reachable goal
print("\n--- Easier drop-off candidates with radius=0.20 ---")
for z in np.linspace(-0.05, 0.25, 13):
    r = k.inverse_position(np.array([0.20, 0.0, z]), seed=r_pickup.joints)
    if r.success:
        delta = r.joints - r_pickup.joints
        max_delta = np.max(np.abs(delta))
        print(f"  z={z:.3f}: joints={np.round(r.joints, 3)}, max_joint_delta={max_delta:.3f} rad")
