# rascl_description

Robot model, controller configuration and launch files.

- `urdf/`: the complete arm with gripper (the file name
  `rasclOnlyBaseShoulder.urdf` is historical)
- `gripper/`: gripper meshes
- `meshes/`: arm meshes, [not included](meshes/README.md)
- `config/`: joint trajectory controller settings

| Launch file | Purpose |
|---|---|
| `display.launch.py` | Show the model in RViz with joint sliders |
| `rascl_control.launch.py` | Start the driver and controllers |

`rascl_control.launch.py` accepts two arguments: `adapter` (EtherCAT network
interface, default `enp2s0`) and `use_fake_hardware` (default `false`).
