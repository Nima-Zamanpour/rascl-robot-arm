# RASCL Hardware Interface

This package provides the `ros2_control` hardware interface plugin for the RASCL robotic arm. It uses the Simple Open EtherCAT Master (SOEM) library (`libsoem`) to communicate with Faulhaber MC5004 drives.

## Architecture and Performance

To achieve high-frequency control loop updates (e.g., 100 Hz) without suffering from EtherCAT SDO timeout spikes and jitter, this hardware interface implements **Thread Decoupling**:

1. **Real-Time Thread (`ros2_control`)**: The `read()` and `write()` methods execute in `< 1 us`. They perform no network I/O and interact exclusively with thread-safe `std::atomic` variables. This guarantees that the `controller_manager` will never overrun due to network delays.
2. **Background SDO Thread (`sdo_worker`)**: A dedicated background thread handles the blocking `ecx_SDOread` and `ecx_SDOwrite` calls. It constantly polls the physical hardware and updates the atomic variables.
3. **EMI Mitigation (Mode 8 Step-Limiter)**: To prevent massive step inputs that generate Electromagnetic Interference (EMI) and corrupt the EtherCAT mailbox, the drives are operated in **Cyclic Synchronous Position Mode (Mode 8)**. Because SDO updates are much slower than the drive's internal interpolation, the background thread implements a mathematical Step Limiter. This mathematically caps the maximum allowed position jump per SDO write, guaranteeing smooth trajectories and preventing current spikes and mailbox timeouts.

## Calibration & Physical Limits

This package includes a standalone dynamic calibration utility that automatically discovers the true physical limits of each joint.

### Running the Calibration
Before launching the full `ros2_control` stack for the first time, you should run the calibration tool. Make sure the robot is powered on and the EtherCAT network is connected:

```bash
ros2 run rascl_hardware_interface rascl_calibrate_limits enp2s0
```
*(Replace `enp2s0` with your actual network interface if it differs).*

### What happens during calibration?
1. The tool places the drives in **Mode 6 (Homing)** and homes all joints to their middle sensor so they are perfectly centered at `0.0 rad`.
2. It then switches to **Mode 1 (Profile Position Mode)** and smoothly rotates each joint towards its extreme ends.
3. The instant the physical limit switch triggers, the tool records the exact encoder angle.
4. It repeats this for the negative and positive directions of all 3 main joints.
5. The exact physical boundaries are automatically saved to `rascl_calibration.txt` in your active workspace.

### Loading Limits
When you launch the `rascl_hardware_interface` via `ros2_control`, it automatically looks for `rascl_calibration.txt` in the active directory. If found, it safely clamps all ROS 2 commands to these exact physical limits, guaranteeing the robot can never crash into its own hard stops!
## Usage

The hardware interface is automatically loaded by the `controller_manager` via the URDF `<ros2_control>` tag.

To launch the real robot:
```bash
ros2 launch rascl_description rascl_control.launch.py
```

## Interacting with the Robot

Once the robot is launched, you can interact with it using standard ROS 2 tools.

### Viewing Joint States
To see the real-time physical joint values (positions, velocities, etc.) as read from the encoders:
```bash
ros2 topic echo /joint_states
```

### Commanding the Robot
The easiest way to move the robot manually is to use the `rqt_joint_trajectory_controller` GUI plugin:
```bash
ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller
```

Alternatively, you can send an action goal directly from the terminal to the trajectory controller:
```bash
ros2 action send_goal /rascl_arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {
    joint_names: ['shoulder_joint', 'upperarm_joint', 'lowerarm_joint', 'gripper_shaft_joint'],
    points: [
      {
        positions: [0.5, 0.5, 0.5, 0.0],
        time_from_start: {sec: 2, nanosec: 0}
      }
    ]
  }
}"
```
