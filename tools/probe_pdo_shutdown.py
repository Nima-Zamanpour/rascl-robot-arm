#!/usr/bin/env python3
"""Send only CiA402 shutdown (0x0006) through RxPDO and report all states."""

import argparse
import struct
import time

import pysoem


def sdo_read_retry(
    slave: pysoem.CdefSlave, index: int, subindex: int
) -> bytes:
    for attempt in range(5):
        try:
            return slave.sdo_read(index, subindex)
        except pysoem.WkcError:
            if attempt == 4:
                raise
            time.sleep(0.05)
    raise RuntimeError("unreachable")


def sdo_write_retry(
    slave: pysoem.CdefSlave, index: int, subindex: int, value: bytes
) -> None:
    for attempt in range(5):
        try:
            slave.sdo_write(index, subindex, value)
            return
        except pysoem.WkcError:
            if attempt == 4:
                raise
            time.sleep(0.05)


def read_i32(slave: pysoem.CdefSlave, index: int) -> int:
    return struct.unpack("<i", sdo_read_retry(slave, index, 0))[0]


def status_from_pdo(slave: pysoem.CdefSlave) -> int:
    return struct.unpack_from("<H", slave.input, 0)[0]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("interface")
    parser.add_argument(
        "--reset-faults",
        action="store_true",
        help="pulse CiA402 fault reset over SDO before the shutdown PDO probe",
    )
    parser.add_argument(
        "--switch-on-probe",
        action="store_true",
        help="briefly send 0x0007 through PDO, then return to shutdown",
    )
    args = parser.parse_args()

    master = pysoem.Master()
    master.open(args.interface)
    try:
        count = master.config_init()
        if count != 4:
            raise RuntimeError(f"expected 4 EtherCAT slaves, found {count}")
        if args.reset_faults:
            for number, slave in enumerate(master.slaves, start=1):
                statusword = struct.unpack(
                    "<H", sdo_read_retry(slave, 0x6041, 0)
                )[0]
                if statusword & 0x0008:
                    print(
                        f"slave={number} fault reset via SDO "
                        f"(initial status=0x{statusword:04x})",
                        flush=True,
                    )
                    for controlword in (0x0000, 0x0080, 0x0006):
                        sdo_write_retry(
                            slave, 0x6040, 0,
                            struct.pack("<H", controlword),
                        )
                        time.sleep(0.05)
        master.config_map()

        starts = [read_i32(slave, 0x6064) for slave in master.slaves]
        shutdown_outputs = [
            struct.pack("<Hi", 0x0006, start) for start in starts
        ]
        for slave, output in zip(master.slaves, shutdown_outputs):
            slave.output = output

        master.state = pysoem.SAFEOP_STATE
        master.write_state()
        master.state_check(pysoem.SAFEOP_STATE, 2_000_000)

        # Valid output data must be exchanged before requesting OP.
        master.send_processdata()
        master.receive_processdata(2_000)
        master.state = pysoem.OP_STATE
        master.write_state()

        for cycle in range(100):
            for slave, output in zip(master.slaves, shutdown_outputs):
                slave.output = output
            master.send_processdata()
            wkc = master.receive_processdata(2_000)
            if cycle % 10 == 0 or cycle == 99:
                statuses = " ".join(
                    f"S{number}=0x{status_from_pdo(slave):04x}"
                    for number, slave in enumerate(master.slaves, start=1)
                )
                print(
                    f"cycle={cycle:02d} WKC={wkc}/{master.expected_wkc} "
                    f"{statuses}",
                    flush=True,
                )
            time.sleep(0.01)

        if args.switch_on_probe:
            switch_on_outputs = [
                struct.pack("<Hi", 0x0007, start) for start in starts
            ]
            for cycle in range(50):
                for slave, output in zip(master.slaves, switch_on_outputs):
                    slave.output = output
                master.send_processdata()
                wkc = master.receive_processdata(2_000)
                if cycle % 10 == 0 or cycle == 49:
                    statuses = " ".join(
                        f"S{number}=0x{status_from_pdo(slave):04x}"
                        for number, slave in enumerate(master.slaves, start=1)
                    )
                    print(
                        f"switch cycle={cycle:02d} "
                        f"WKC={wkc}/{master.expected_wkc} {statuses}",
                        flush=True,
                    )
                time.sleep(0.01)

            for number, slave in enumerate(master.slaves, start=1):
                controlword = struct.unpack(
                    "<H", sdo_read_retry(slave, 0x6040, 0)
                )[0]
                print(
                    f"switch slave={number} controlword=0x{controlword:04x} "
                    f"statusword=0x{status_from_pdo(slave):04x}",
                    flush=True,
                )

            for _ in range(20):
                for slave, output in zip(master.slaves, shutdown_outputs):
                    slave.output = output
                master.send_processdata()
                master.receive_processdata(2_000)
                time.sleep(0.01)

        master.read_state()
        for number, slave in enumerate(master.slaves, start=1):
            controlword = struct.unpack(
                "<H", sdo_read_retry(slave, 0x6040, 0)
            )[0]
            statusword = struct.unpack(
                "<H", sdo_read_retry(slave, 0x6041, 0)
            )[0]
            print(
                f"slave={number} AL=0x{slave.state:02x} "
                f"controlword=0x{controlword:04x} statusword=0x{statusword:04x}"
            )
    finally:
        master.close()


if __name__ == "__main__":
    main()
