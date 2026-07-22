# WP3 application

This package separates arm kinematics from gripper actuation. Pinocchio loads the
installed `rascl_description` URDF and solves only these joints:

* `shoulder_joint`: base yaw
* `upperarm_joint`: upper arm motion
* `lowerarm_joint`: lower arm motion

The fixed transform to `gripper_base` is included in the tool frame. The
`gripper_shaft_joint` is reserved for open/close commands and is not part of IK.
Task 2 moves this continuous joint by the relative `gripper_close_delta`, closes
after pickup, and opens again at the placement goal. The initial calibration is
`+0.5 rad`; reverse its sign in `config/wp3.yaml` if the mechanism moves open.

## First simulation run

Build inside the ROS container, source the workspace, and start the existing
description/controller launch with fake hardware enabled. Then run the WP3 task
launch file. The sample CSV is only a controller smoke test; it is not the final
three-cube trajectory.

```bash
colcon build --symlink-install --packages-select rascl_wp3_ss26_group2
source install/local_setup.bash
ros2 launch rascl_description rascl_control.launch.py
ros2 launch rascl_wp3_ss26_group2 wp3_tsk1.launch.py
```

## Feasible region

The current YAML uses a temporary reachable smoke-test goal at radius `0.24 m`
and must be replaced with values produced by the workspace/collision sampling
tool before task 2 is used for tutor validation. The final values must describe
the complete collision-free, reachable annulus, not a convenience restriction.
The task-2 goal radius must equal the measured maximum.

## Offline trajectory format

`data/task1_trajectory.csv` contains `time_from_start` followed by the three arm
joint positions in radians. Generated trajectories must have strictly increasing
timestamps and must be produced by `trajectory.minimum_jerk_segment` or
`concatenate_segments`. The checked-in sample is intentionally minimal and must
be replaced with the documented cube-1/cube-2/cube-3 sequence.