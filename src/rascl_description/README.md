# RASCL Description

This package contains the robot description and configuration files for the RASCL robotic arm.

## Structure

- **`urdf/`**: Contains the physical description of the robot (`rascl.urdf`, `rasclOnlyBaseShoulder.urdf`). The URDF includes the `<ros2_control>` tags which bind the virtual joints to the physical `rascl_hardware_interface` plugin.
- **`meshes/`**: Contains the visual and collision geometry for the robot links (e.g., base, shoulder, arms, gripper).
- **`config/`**: Contains `rascl_controllers.yaml`, which configures the `joint_state_broadcaster` and the `joint_trajectory_controller`.
- **`launch/`**: Launch files to easily bring up the robot environment.
- **`rviz/`**: Pre-configured RViz visualization setups.

## Launching

To launch the real robot with physical hardware control:
```bash
ros2 launch rascl_description rascl_control.launch.py
```
This will:
1. Load the URDF.
2. Start the `robot_state_publisher`.
3. Spawn the `controller_manager` with the custom `rascl_hardware_interface`.
4. Spawn the `joint_state_broadcaster` and `rascl_arm_controller`.
