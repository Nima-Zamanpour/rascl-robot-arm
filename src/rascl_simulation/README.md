# rascl_simulation

Runs the stacking task without the robot. The arm, the gripper and the cubes are
simulated with [MuJoCo](https://mujoco.org) and shown in RViz.

```bash
ros2 launch rascl_simulation task1_demo.launch.py
```

## How it works

```
wp3_tsk1 -> joint_trajectory_controller -> joint_state_topic plugin -> physics_sim
                      ^                                                     |
                      +------------- simulated motor positions -------------+
```

The task node, the controller and its settings are the ones used on the robot.
`physics_sim` takes the place of the motor drives, so the controller works with
what the simulated arm really does:

- The gripper finds its closed end stop by stalling against it, as on the robot.
- Cubes are held by friction only. They can slip, tip over or be knocked down.
- The arm collides with cubes, and cubes collide with each other.

## Planning

`sim_task1_trajectory.csv` uses the cube layout and minimum-jerk code of the real
task, but it is planned for the model:

```bash
pip install mujoco
python3 tools/generate_sim_task1.py
```

The planner carries each cube above everything standing on the plate, then
rehearses the plan in the simulation. The gripper tilts by up to 38 degrees
between picking and placing, so a cube shifts when it is set down flat. The
planner measures that shift and corrects for it. It refuses to save a plan with a
collision.

## Limits

- **Assumed values:** cube mass (50 g), friction and grip force (15 N) were not
  measured. The tower also stood, without collisions, with friction of the fingers
  from 0.3 to 1.2, a cube mass from 20 to 200 g and a grip force from 5 to 30 N,
  changing one value at a time.
- **Simplified shapes:** collisions use boxes and cylinders, not the exact parts.
- **Unverified height:** the motors report zero at their home sensors, which is not
  the zero pose of the URDF. The offsets in
  [`arm_model.py`](rascl_simulation/arm_model.py) reproduce the 15 measured grasp
  points to about 5 mm, but all points were measured at one height.

Do not use this model or its trajectory to command the real arm.
