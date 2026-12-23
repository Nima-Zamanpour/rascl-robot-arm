# rascl_simulation

Runs the arm without the robot. The arm, the gripper and the cubes are simulated with
[MuJoCo](https://mujoco.org) and shown in RViz. There are two demos:

```bash
ros2 launch rascl_simulation task1_demo.launch.py    # stack three cubes
ros2 launch rascl_simulation sort_demo.launch.py     # find and sort cubes with a camera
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

## Planning the stacking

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

## Sorting with the camera

```
physics_sim --picture--> cube_detector --cube positions--> sort_cubes
     ^                                                         |
     +------------- joint_trajectory_controller <--------------+
```

The three cubes start at random positions and angles. Their true positions are never
passed on: `sort_cubes` knows only what the camera sees.

1. **Look.** The camera sits on the gripper and looks at the plate from three sides.
   Each square of the plate has its own marker, so every picture shows where the
   camera is ([details](../rascl_vision/README.md)).
2. **Nudge.** The arm has no wrist and can only grip a cube that points along the arm.
   Squeezing a rotated cube does not straighten it, so the arm pushes it slightly off
   centre with the side of the closed gripper, which turns it. The distance for each
   angle comes from 1,980 simulated pushes
   ([`nudges.csv`](rascl_simulation/nudges.csv), made by `tools/generate_nudges.py`).
3. **Look again.** If the cube is still more than 3 degrees off, the arm repeats the
   nudge. If another cube is in the way, it first makes room.
4. **Sort.** The arm grips the cube and puts it on the square of its colour. If the
   gripper closes further than a cube allows, it is empty and the arm tries again.

**Results.** In 200 random layouts that were not used for development, the arm sorted
all three cubes in 194. The median distance from the goal was 0.7 mm, the largest
1.7 mm. In the other six, it left cubes that stood too close together or at the edge
of its reach. In three layouts a finger touched a neighbouring cube without harm.

The procedure is in [`sorting.py`](rascl_simulation/sorting.py) and does not depend on
ROS, so [`trial.py`](rascl_simulation/trial.py) can test a layout in a few seconds.

## Limits

- **Assumed values:** cube mass (50 g), friction and grip force (15 N) were not
  measured. The tower also stood, without collisions, with friction of the fingers
  from 0.3 to 1.2, a cube mass from 20 to 200 g and a grip force from 5 to 30 N,
  changing one value at a time.
- **Sorting with other values:** 16 layouts each were repeated with different friction,
  cube mass (20 and 150 g) and grip force (6 and 30 N). At least 15 of 16 were sorted
  every time.
- **Ideal camera:** no lens distortion, noise or motion blur, and even lighting. A real
  camera would need calibration and adjusted colours.
- **Simplified shapes:** collisions use boxes and cylinders, not the exact parts.
- **Unverified height:** the motors report zero at their home sensors, which is not
  the zero pose of the URDF. The offsets in
  [`arm_model.py`](rascl_simulation/arm_model.py) reproduce the 15 measured grasp
  points to about 5 mm, but all points were measured at one height.

Do not use this model or its trajectory to command the real arm.
