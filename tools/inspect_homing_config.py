#!/usr/bin/env python3
"""Read the drives' stored homing configuration without enabling anything.

The runtime interface starts Mode-6 homing with whatever method the drive has
pre-configured (0x6098 is only ever written for the gripper). This tool dumps
that hidden state so the start-posture dependence of homing can be diagnosed.

Run on the host with the robot connected and NO controller running:
    sudo python3 tools/inspect_homing_config.py enp2s0
"""

import argparse
import struct
import sys

import pysoem


def read_signed(slave, index, subindex, fmt):
    try:
        raw = slave.sdo_read(index, subindex)
        return struct.unpack(fmt, raw)[0]
    except Exception as exc:  # noqa: BLE001 - report and keep dumping
        return f'<read failed: {exc}>'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('ifname', help='network interface, e.g. enp2s0')
    args = parser.parse_args()

    master = pysoem.Master()
    master.open(args.ifname)
    if master.config_init() <= 0:
        print('no EtherCAT slaves found')
        sys.exit(1)
    print(f'found {len(master.slaves)} slaves')

    for number, slave in enumerate(master.slaves, start=1):
        print(f'\n-- slave {number} ({slave.name}) --')
        print(f'  homing method (0x6098):       {read_signed(slave, 0x6098, 0, "<b")}')
        print(f'  speed switch-search (0x6099:1): {read_signed(slave, 0x6099, 1, "<I")}')
        print(f'  speed zero-search  (0x6099:2): {read_signed(slave, 0x6099, 2, "<I")}')
        print(f'  homing acceleration (0x609A): {read_signed(slave, 0x609A, 0, "<I")}')
        print(f'  home offset (0x607C):         {read_signed(slave, 0x607C, 0, "<i")}')
        digital = read_signed(slave, 0x60FD, 0, '<I')
        print(f'  digital inputs (0x60FD):      {digital}')
        if isinstance(digital, int):
            print(f'    negative limit: {bool(digital & 0x1)}, '
                  f'positive limit: {bool(digital & 0x2)}, '
                  f'home switch: {bool(digital & 0x4)}')

    master.close()


if __name__ == '__main__':
    main()
