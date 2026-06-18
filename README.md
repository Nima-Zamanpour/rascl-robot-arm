# RASCL ROS2 Workspace

This is the root directory of the ROS2 workspace used to run the RASCL robot at IRS.

## Development Container

In order to run ROS2 a installation of ROS is needed.
Since this installation is very large and is very hard to be reproducible this project uses a development container.

This container is defined by the [`Dockerfile`](Dockerfile) and can be launched using `podman`.
In order to build the container and run it with the required options a script is available for Windows (TODO) and Linux in order to run the container.
This can be found at the root of the repository and is called [`rosws.sh`](rosws.sh).

Make sure `podman` is [installed](https://podman.io/docs/installation) on your system.
This can be checked by running `podman -v`.

To launch the container run the `rosws` script by running `./rosws.sh` in a terminal.
This may take a few minutes.

## Architecture Overview

This repository is divided into two primary ROS 2 packages:

1. **`rascl_description`**: Contains the physical URDF, collision meshes, RViz configurations, and `ros2_control` parameters for the robot.
2. **`rascl_hardware_interface`**: A custom `SystemInterface` plugin that communicates with the Faulhaber MC5004 motor drives via EtherCAT.

### EtherCAT Communication
This project uses the [Simple Open EtherCAT Master (SOEM)](https://openethercatsociety.github.io/) library (`libsoem`) to communicate with the hardware. For maximum performance and reliability, the hardware interface implements a dedicated background worker thread to handle EtherCAT SDO operations asynchronously, guaranteeing smooth 100 Hz RT-loop execution without network jitter.

For detailed package documentation and usage instructions, please refer to the specific README files inside the `src/rascl_description` and `src/rascl_hardware_interface` directories.
