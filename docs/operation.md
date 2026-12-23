# Operating the real robot

Run every command inside the container. Start it with `./rosws.sh`; running the
script again in another terminal attaches to the same container.

> The joint limits and Task 1 velocities changed after the last hardware run.
> Re-run the limit calibration (step 2) first, and keep the power switch within
> reach.

## 1. Build

```bash
cd /root/ws
colcon build --symlink-install
source install/setup.bash
```

## 2. Measure the joint limits

This moves each arm joint to both of its limit switches, so clear the area
around the arm. Replace `enp2s0` with your EtherCAT network interface.

```bash
ros2 run rascl_hardware_interface rascl_calibrate_limits enp2s0
```

The tool writes `rascl_calibration.txt` to the current folder. The driver reads
the file from the folder it is launched in, so use `/root/ws` for both.

## 3. Start the driver

Place the arm in any position, power it on and wait a few seconds.

```bash
ros2 launch rascl_description rascl_control.launch.py adapter:=enp2s0
```

The arm moves away from the plate and homes all joints. If the launch stops
with an error, power-cycle the robot, reposition the arm and try again. Also
power-cycle after every crash or Ctrl+C.

## 4. Run a task

**Task 1, stacking.** Place the cubes on these plate squares (in mm):

| Cube | Position |
|---|---|
| Cube 1 | (-220, 120) |
| Cubes 2 and 3, stacked with 3 on top | (-30, 170) |
| Keep empty | (-90, 210) and (100, 70) |

```bash
ros2 launch rascl_wp3_ss26_group2 wp3_tsk1.launch.py
```

**Task 2, picking on request.** Start the node and wait for "Gripper
initialized and open, ready for cubes":

```bash
ros2 launch rascl_wp3_ss26_group2 wp3_tsk2.launch.py
```

Then send a cube position in metres from another terminal (`z` is ignored):

```bash
ros2 topic pub --once /goal_poses geometry_msgs/msg/Point "{x: -0.03, y: 0.17, z: 0.0}"
```

Every cube goes to (250, 30) mm. Remove it before sending the next one.

## Recalibrating the positions

Only needed when the arm or gripper geometry changes. Keep the driver running
and stop the task nodes.

1. Run `python3 tools/jog.py`, move the gripper over a cube on a known square
   and record it with `r X Y`.
2. Fit the model: `python3 tools/fit_polar.py calib_points.csv --skip=0,1,2,3,4,5`.
   The skipped rows were recorded before a homing fix.
3. Copy the printed values into `src/rascl_wp3_ss26_group2/config/wp3.yaml`.
   Keep only one posture per radius.
4. Rebuild, then regenerate Task 1: `python3 tools/generate_task1.py`.
