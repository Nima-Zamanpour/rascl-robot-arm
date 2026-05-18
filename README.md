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

## EtherCAT

This software is using [SOEM](add link here)

[Docs](https://deepwiki.com/OpenEtherCATsociety/SOEM/2.1-ethercat-master-core)

### Testing

Read 60 41
TxPDO1
