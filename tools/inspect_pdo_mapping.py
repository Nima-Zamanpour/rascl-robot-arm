#!/usr/bin/env python3
"""Read and print the assigned EtherCAT PDO layout without enabling drives."""

import argparse
import struct

import pysoem


OBJECT_NAMES = {
    0x6040: "controlword",
    0x6041: "statusword",
    0x6060: "modes_of_operation",
    0x6061: "modes_of_operation_display",
    0x6064: "position_actual_value",
    0x607A: "target_position",
    0x60FD: "digital_inputs",
}


def read_u8(slave: pysoem.CdefSlave, index: int, subindex: int) -> int:
    return struct.unpack("<B", slave.sdo_read(index, subindex))[0]


def read_u16(slave: pysoem.CdefSlave, index: int, subindex: int) -> int:
    return struct.unpack("<H", slave.sdo_read(index, subindex))[0]


def read_u32(slave: pysoem.CdefSlave, index: int, subindex: int) -> int:
    return struct.unpack("<I", slave.sdo_read(index, subindex))[0]


def read_i8(slave: pysoem.CdefSlave, index: int, subindex: int) -> int:
    return struct.unpack("<b", slave.sdo_read(index, subindex))[0]


def read_i32(slave: pysoem.CdefSlave, index: int, subindex: int) -> int:
    return struct.unpack("<i", slave.sdo_read(index, subindex))[0]


def print_assignment(slave: pysoem.CdefSlave, assignment: int, label: str) -> None:
    bit_offset = 0
    pdo_count = read_u8(slave, assignment, 0)
    print(f"  {label} assignment 0x{assignment:04x}: {pdo_count} PDO(s)")
    for assignment_subindex in range(1, pdo_count + 1):
        pdo_index = read_u16(slave, assignment, assignment_subindex)
        entry_count = read_u8(slave, pdo_index, 0)
        print(f"    PDO 0x{pdo_index:04x}: {entry_count} entries")
        for entry_subindex in range(1, entry_count + 1):
            mapping = read_u32(slave, pdo_index, entry_subindex)
            object_index = (mapping >> 16) & 0xFFFF
            object_subindex = (mapping >> 8) & 0xFF
            bit_length = mapping & 0xFF
            name = OBJECT_NAMES.get(object_index, "unknown")
            print(
                f"      bit {bit_offset:3d} (byte {bit_offset // 8:2d}): "
                f"0x{object_index:04x}:{object_subindex:02x} "
                f"{bit_length:2d} bit  {name}"
            )
            bit_offset += bit_length
    print(f"    total: {bit_offset} bits ({(bit_offset + 7) // 8} bytes)")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("interface")
    args = parser.parse_args()

    master = pysoem.Master()
    master.open(args.interface)
    try:
        slave_count = master.config_init()
        print(f"Found {slave_count} slave(s) on {args.interface}")
        for number, slave in enumerate(master.slaves, start=1):
            print(f"Slave {number}: {slave.name}")
            statusword = read_u16(slave, 0x6041, 0)
            controlword = read_u16(slave, 0x6040, 0)
            error_register = read_u8(slave, 0x1001, 0)
            fault_register = read_u16(slave, 0x2320, 0)
            error_history_count = read_u8(slave, 0x1003, 0)
            latest_error = (
                read_u32(slave, 0x1003, 1)
                if error_history_count > 0
                else 0
            )
            displayed_mode = read_i8(slave, 0x6061, 0)
            actual_position = read_i32(slave, 0x6064, 0)
            target_position = read_i32(slave, 0x607A, 0)
            print(
                f"  state: control=0x{controlword:04x} "
                f"status=0x{statusword:04x} "
                f"error_register=0x{error_register:02x} "
                f"fault_register=0x{fault_register:04x} "
                f"latest_error=0x{latest_error:08x} "
                f"mode={displayed_mode} "
                f"actual={actual_position} target={target_position}"
            )
            print_assignment(slave, 0x1C12, "RxPDO")
            print_assignment(slave, 0x1C13, "TxPDO")
    finally:
        master.close()


if __name__ == "__main__":
    main()
