# WP3 application (group 2)

Two ROS 2 nodes execute the WP3 pick-and-place tasks on the RASCL arm:

* `wp3_tsk1` -- offline task: executes a precomputed minimum-jerk
  trajectory that stacks three cubes into a tower.
* `wp3_tsk2` -- online task: picks cubes published at runtime on
  `/goal_poses` and places every one on the fixed drop-off point.

Both use the position-streaming CSP pipeline of `rascl_hardware_interface`
and the joint-trajectory controller from `rascl_description`.

## Startup procedure

1. Place the arm in a free mid-air posture (any posture works; resting on
   the plate is also safe -- the interface tucks the arm away from the
   plate before homing).
2. Power the robot, wait a few seconds, then launch the driver stack:

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ros2 launch rascl_description rascl_control.launch.py
   ```

   Homing runs on every joint with a torque watchdog; the launch REFUSES
   to start (clear error in the log) instead of ever accepting a wrong
   zero. If it aborts: power-cycle the robot, reposition the arm, retry.
3. Launch the task node (`wp3_tsk1.launch.py` or `wp3_tsk2.launch.py`).
   Every task node first initializes the gripper (see below) before
   accepting work.

After a crash or Ctrl+C, power-cycle the robot before relaunching.

## Feasible region -- how it was determined

Positions computed from the URDF deviate from the real arm at centimetre level
(the zero positions of the motors and the URDF differ), so ALL
positioning is based on an empirical polar calibration
(`rascl_wp3_ss26_group2/polar.py`):

```
plate_xy = origin + R(shoulder_scale * q1 + azimuth_offset) @ [radius(q2, q3), tangential]
```

* Data collection: the arm was jogged (`tools/jog.py`) so that the claw
  perfectly straddled a cube standing on a known plate square, at grasp
  height; joints and square coordinates were recorded (`r X Y` command)
  into `calib_points.csv`. 15 points cover the full azimuth range and
  radii from the innermost to the outermost graspable posture.
* Model fit: `tools/fit_polar.py` fits origin, azimuth offset, tangential
  fork offset, one radius per (q2, q3) posture, and the shoulder scale.
  The shoulder transmission differs from the configured encoder scaling
  by exactly 5:4 (fitted 1.25024) -- without this term the fit degrades
  from 1.9 mm RMS to 9.5 mm with azimuth-dependent errors.
* Result (2026-07-28): XY RMS **1.9 mm**, max 4.0 mm.

The feasible annulus follows from the calibrated posture table and is
limited ONLY by kinematics, as required:

* **minimum radius 0.1247 m** -- innermost graspable posture
  (q2 = 0.6388, q3 = -0.84): the lowerarm cannot fold further while the
  claw still reaches cube height without self-collision.
* **maximum radius 0.2540 m** -- outermost posture (q2 = 0.69,
  q3 = -0.12): the arm is at full useful extension; beyond it the claw
  can no longer reach cube height.

The task-2 drop-off `(0.250, 0.030)` sits ON the maximum feasible radius
(right side of the robot), as the task demands. It is a measured
calibration anchor (fit residual 0.8 mm).

## Gripper

The claw is screw-driven with no sensors, and homing re-zeroes its
encoder wherever it happens to stand. Every task node therefore
references the claw at startup:

1. lift the arm off the plate,
2. drive the shaft in the CLOSING direction until the firm stall at the
   closed end stop (the open end must never be used: the mechanism slips
   there and over-driving disengages the claw gear),
3. open by `gripper_ready_from_closed` to the ready opening.

Grasping is a **stall-grasp**: the shaft is commanded
`gripper_close_delta` past the ready opening, deliberately past the grip
point, so the drive stalls on the cube and holds it with real torque.
The hardware interface widens the gripper's following-error window and
the controller's gripper goal tolerance is effectively disabled for this
reason. All values (`ready_from_closed` = 800, `close_delta` = 420,
grip point ~439 from closed) were measured with `tools/jog.py`.

## Task 1 -- offline stacking

* Input: `data/task1_layout.yaml` -- cube squares, tower square, cube
  size, per-level radial compensation, timing.
* Generator: `tools/generate_task1.py` converts the layout through the
  polar calibration into one continuous minimum-jerk trajectory
  (`trajectory.minimum_jerk_segment` / `concatenate_segments`) and writes
  `data/task1_trajectory.csv` (deliverable output).
* Execution: `wp3_tsk1` initializes the gripper, bridges to the first
  trajectory point and streams the whole file; the gripper CSV column is
  relative to the ready opening and gets anchored at runtime.

Layout rules encoded (see wp3 task sheet): cube 1 at the largest radius
left of the reference switch; cubes 2+3 stacked near the switch at an
in-between radius; the tower at the smallest radius on the right; stack
order 1-2-3. Cube 3 is parked once because it starts on top of cube 2
but ends on top of the tower.

Motion-safety rules built into the generator:

* loaded transfers rotate at the SOURCE radius first, then move
  radially -- a direct joint-space line would drag the carried cube
  through stacks at intermediate radii;
* around the tower, all lateral motion happens at a clearance height one
  full cube above the stack top (the claw fingers reach ~one cube below
  the fork);
* placements release `place_height` above the plane and higher stack
  levels get a small inward radial compensation (`level_radial_comp_mm`,
  measured on hardware).

Regenerate after any layout change:

```bash
python3 tools/generate_task1.py
```

## Task 2 -- online pick and place

`wp3_tsk2` subscribes to `/goal_poses` (`geometry_msgs/msg/Point`, XY in
plate metres). For each cube: solve the polar model, travel at a safe
height, descend, stall-grasp, transfer, set down gently on the drop-off
point, retreat, and wait for the next cube. Cubes outside the calibrated
annulus or the shoulder range are rejected with a log message.

Manual test:

```bash
ros2 topic pub --once /goal_poses geometry_msgs/msg/Point "{x: -0.03, y: 0.17, z: 0.0}"
```

All parameters live in `config/wp3.yaml` with comments documenting every
measured value and its origin.

## Trajectory file format

`data/task1_trajectory.csv`: `time_from_start` followed by the three arm
joints and the gripper shaft (radians; gripper relative to the ready
opening). Timestamps strictly increase; the file is produced exclusively
by `tools/generate_task1.py`.
