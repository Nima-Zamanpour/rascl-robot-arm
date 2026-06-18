# RASCL Hardware Interface

This package provides the `ros2_control` hardware interface plugin for the RASCL robotic arm. It uses the Simple Open EtherCAT Master (SOEM) library (`libsoem`) to communicate with Faulhaber MC5004 drives.

## Architecture and Performance

To achieve high-frequency control loop updates (e.g., 100 Hz) without suffering from EtherCAT SDO timeout spikes and jitter, this hardware interface implements **Thread Decoupling**:

1. **Real-Time Thread (`ros2_control`)**: The `read()` and `write()` methods execute in `< 1 us`. They perform no network I/O and interact exclusively with thread-safe `std::atomic` variables. This guarantees that the `controller_manager` will never overrun due to network delays.
2. **Background SDO Thread (`sdo_worker`)**: A dedicated background thread handles the blocking `ecx_SDOread` and `ecx_SDOwrite` calls. It constantly polls the physical hardware and updates the atomic variables.
3. **EMI Mitigation (Mode 1)**: To prevent massive step inputs that generate Electromagnetic Interference (EMI) and corrupt the EtherCAT mailbox, the drives are operated in **Profile Position Mode (Mode 1)** rather than Cyclic Synchronous Position (Mode 8). The background thread cleverly caches targets and toggles the Controlword's "New Setpoint" bit only when necessary, ensuring smooth, hardware-interpolated trajectories.

## Calibration

This package includes a dynamic calibration utility to automatically discover joint limits.
- **`rascl_calibrate_limits`**: An executable that performs a physical sweep of the limit switches to calculate exact software limits. The limits are saved to `rascl_calibration.txt` and automatically loaded by the hardware interface on activation.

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
