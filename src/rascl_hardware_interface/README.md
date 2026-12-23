# rascl_hardware_interface

`ros2_control` driver for the arm. It controls four Faulhaber MC5004 drives over
EtherCAT using [SOEM](https://github.com/OpenEtherCATsociety/SOEM).

## Design

- **Separate bus thread.** `cyclic_worker` exchanges process data with the
  drives about every 10 ms. `read()` and `write()` only touch atomic variables,
  so the 100 Hz control loop never waits for the network.
- **Position streaming.** The drives run in Cyclic Synchronous Position mode.
  Each cycle limits the step size, so a sudden jump in the command cannot become
  a sudden jump of the arm.
- **No mailbox traffic during motion.** Noise from the motors corrupts mailbox
  replies, which can crash SOEM. Settings are only written while the motors
  stand still, and every mode change is read back.
- **Guarded homing.** The arm first moves away from the plate. Homing stops if a
  joint keeps pressing against something, and the driver refuses to start if any
  joint did not find its home position.

## Joint limits

`rascl_calibrate_limits` moves each arm joint to its limit switches and writes
`rascl_calibration.txt`. The driver loads that file from the folder it is
launched in and clamps every command to it. Without the file, it uses the
slightly tighter defaults in the header.

Both programs take their encoder scale from
[`joint_scaling.hpp`](include/rascl_hardware_interface/joint_scaling.hpp). The
limits are only valid if the two match.

## Programs

| Program | Purpose |
|---|---|
| `rascl_calibrate_limits <interface>` | Measure the joint limits |
| `rascl_csp_probe <interface> [slave] [counts]` | Test position streaming on its own |
