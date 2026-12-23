# rascl_simulation

Shows the arm stacking three cubes in RViz, without the robot.

```bash
ros2 launch rascl_simulation task1_demo.launch.py
```

## What is real and what is simulated

| Part | In the demo |
|---|---|
| Task node (`wp3_tsk1`), including gripper start-up | Same code as on the robot |
| `joint_trajectory_controller` and its settings | Same as on the robot |
| Trajectory | Same cube layout and minimum-jerk code, but planned for the model |
| Motors | Simulated: they follow commands exactly |
| Cubes | Simulated without physics: they stick to the closed gripper and drop onto whatever is below |

The demo therefore checks the software and the motion plan. It does not predict
grip strength or whether a real tower would stay up.

## Matching the model to the motors

The motors report zero at their home sensors, which is not the zero pose of the
URDF. Fitting a constant offset per joint, the 1.25 shoulder scale and a
reversed lower-arm direction makes the URDF agree with the 15 measured grasp
points to about 5 mm. The values are in
[`arm_model.py`](rascl_simulation/arm_model.py).

All points were measured at one height, so vertical motion is unverified. Do not
use this model to command the real arm.

## Planning again

```bash
python3 tools/generate_sim_task1.py
```
