# RASCL robot arm: gripper, EtherCAT driver and pick-and-place

ROS 2 software for a small three-joint robot arm with a custom 3D-printed
gripper. It covers the whole stack: the gripper itself, a C++ `ros2_control`
driver that talks to four motor drives over EtherCAT, and two pick-and-place
applications.

This was a team project by group 2 in the RASCL lab course at the Karlsruhe
Institute of Technology (KIT), summer semester 2026.

![The arm stacks three cubes in RViz](docs/images/task1_demo.gif)

*Simulation in RViz, about 4x speed. The task node and controller are the ones used
on the robot; the arm, gripper and cubes are simulated with MuJoCo physics.*

![The arm finds three cubes with its camera, nudges them square and sorts them](docs/images/sort_demo.gif)

*Added after the lab, simulation only, about 6x speed: a camera on the arm finds the
cubes (left). The arm nudges rotated cubes square, then sorts them by colour.*

## What it does

- **Task 1, stacking:** builds a tower of three cubes from a minimum-jerk
  trajectory that is computed offline (158.9 s, 15,891 points).
- **Task 2, picking on request:** receives cube positions on a ROS topic while
  running, picks each cube and places it at a fixed goal.
- **Sorting with a camera (simulation only):** finds randomly placed cubes with a
  camera on the arm, turns them square by nudging and sorts them by colour.

## How it works

| Package | Purpose |
|---|---|
| [`rascl_hardware_interface`](src/rascl_hardware_interface) | C++ driver for Faulhaber MC5004 drives: homing, fault handling and position streaming (CSP mode) |
| [`rascl_description`](src/rascl_description) | URDF, controller configuration and launch files |
| [`rascl_wp3_ss26_group2`](src/rascl_wp3_ss26_group2) | Trajectory generation, calibration model and the two task nodes |
| [`rascl_vision`](src/rascl_vision) | Finds cubes on an indexed plate in camera images (OpenCV) |
| [`rascl_simulation`](src/rascl_simulation) | Physics simulation (MuJoCo), the sorting task and both demos |
| [`motor_test`](src/motor_test) | Earlier single-motor exercise: moves a clock hand to hour positions |

Three parts were harder than expected:

- **Calibration instead of CAD geometry.** Positions computed from the URDF were
  off by centimetres, so the arm is positioned from 15 measured points. The
  fitted model has an RMS error of 1.9 mm (4.0 mm at most). Building the
  simulation later showed the likely cause: the motors and the URDF use
  different zero positions.
  [How the reachable region was determined](src/rascl_wp3_ss26_group2/docs/README.md)
- **Reliable communication.** Electrical noise from moving motors corrupted
  EtherCAT mailbox messages and crashed the driver. It now uses only cyclic
  process data while the motors move.
- **Gripping without sensors.** The gripper finds its closed end stop at
  startup, then holds a cube by deliberately stalling against it.

![Top view of the workspace with the calibration points and the Task 1 cube positions](docs/images/workspace.png)

![Joint positions over time for the Task 1 stacking trajectory](docs/images/task1_trajectory.png)

## Try it without the robot

You need Linux (or WSL) with Docker. Build and start the container:

```bash
./rosws.sh
```

Inside the container, build the workspace and start the demo:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch rascl_simulation task1_demo.launch.py
```

RViz opens and the arm builds the tower in about a minute and a half. For the
sorting task with the camera:

```bash
ros2 launch rascl_simulation sort_demo.launch.py
```

Add `seed:=7` or any other number for a different random layout. The
[simulation README](src/rascl_simulation/README.md) explains what is simulated and
how the sorting works.

To run it on the real arm, follow the [operating guide](docs/operation.md).

## Tests

The tests cover the trajectory maths, the calibration model, the joint limits, the
cube detection and both simulated tasks. They need neither ROS nor the robot:

```bash
pip install numpy pyyaml pytest mujoco opencv-python-headless
python3 -m pytest src/rascl_wp3_ss26_group2/test
python3 -m pytest src/rascl_vision/test
python3 -m pytest src/rascl_simulation/test
```

## Changes since the lab

These were made while preparing this repository and have **not been run on the
robot**:

- The joint limits were 25 % too wide, because the limit calibration tool and
  the driver used different encoder scales. Both now share one definition, and
  the stored limits were converted.
- Task 1 now sends the planned velocities instead of zero at every point.
- The physics simulation, the camera and the sorting task are new.
- The URDF had the gripper fingers 5 mm off centre, and their collision shapes
  43 mm too far forward. Both are corrected.
- The network interface and simulated hardware are launch arguments.

Re-run the limit calibration before using these changes on hardware.

## Gripper

<img src="docs/images/gripper_print.png" alt="Gripper parts arranged on the print bed" width="256">

The gripper is screw-driven and printed in PETG. The print file for a Prusa
MK3S is [`hardware/gripper/gripper.3mf`](hardware/gripper/gripper.3mf).

## Not included

The meshes of the arm itself and the course documents belong to the institute.
Without the meshes, RViz shows only the gripper and the cubes; see
[`meshes/README.md`](src/rascl_description/meshes/README.md).

## Credits

Built by RASCL lab group 2: Nima Zamanpour, Zhepei and Jinxi. The container
setup is based on the template provided by the course. The driver uses
[SOEM](https://github.com/OpenEtherCATsociety/SOEM).

## License

The team's own work is available under the [MIT License](LICENSE). Exceptions:

- `Dockerfile` and `rosws.sh` are based on the course template.
- The style checks in `src/motor_test/test` are from Open Robotics (Apache 2.0).
- The driver links against SOEM, which is licensed under GPLv3 (or
  commercially), so compiled versions of the driver must follow those terms.
