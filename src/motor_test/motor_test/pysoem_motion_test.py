import time
import sys
import os
import pysoem


def detect_interface():
    """Auto-detect EtherCAT interface (first non-lo/eth0/docker interface)."""
    skip = {"lo", "eth0", "docker0"}
    try:
        interfaces = os.listdir("/sys/class/net/")
        for iface in interfaces:
            if iface not in skip and not iface.startswith("docker") and not iface.startswith("veth"):
                return iface
    except OSError:
        pass
    return "robot_interface"


# Interface: command line arg > auto-detect > default
if len(sys.argv) > 1:
    IFACE = sys.argv[1]
else:
    IFACE = detect_interface()

COUNTS_PER_REV = 1320000  # measured: one full revolution = ~1320000 counts

# Clock positions in encoder counts (absolute)
CLOCK_POSITION = {
    12: 0,
    3: COUNTS_PER_REV // 4,       # 90000
    6: COUNTS_PER_REV // 2,       # 180000
    9: COUNTS_PER_REV * 3 // 4,   # 270000
}

# Timeout for waiting on target reached
MOVE_TIMEOUT = 10.0  # seconds


def connect_master():
    """Open EtherCAT master and bring slaves to PRE-OP state."""
    master = pysoem.Master()
    master.open(IFACE)

    num_slaves = master.config_init()
    if num_slaves <= 0:
        raise RuntimeError("No EtherCAT slaves found")

    print(f"Found {num_slaves} slave(s)")

    master.config_map()
    master.state = pysoem.PREOP_STATE
    master.write_state()
    time.sleep(0.5)

    master.state_check(pysoem.PREOP_STATE, timeout=5_000_000)
    print("Slaves in PRE-OP state")

    return master


def read_statusword(slave):
    data = slave.sdo_read(0x6041, 0)
    return int.from_bytes(data, byteorder="little")


def write_controlword(slave, value):
    slave.sdo_write(0x6040, 0, value.to_bytes(2, byteorder="little"))


def read_actual_position(slave):
    data = slave.sdo_read(0x6064, 0)
    return int.from_bytes(data, byteorder="little", signed=True)


def wait_target_reached(slave, timeout=MOVE_TIMEOUT):
    """Poll statusword until target reached (bit 10) is set."""
    start = time.time()
    while time.time() - start < timeout:
        sw = read_statusword(slave)
        if sw & (1 << 10):  # bit 10 = target reached
            return True
        time.sleep(0.05)
    print(f"WARNING: Target not reached within {timeout}s (statusword: 0x{read_statusword(slave):04X})")
    return False


def enable_drive(slave):
    """CiA402 state machine: transition to Operation Enabled."""
    print("Enabling CiA402 drive...")

    # Fault reset (in case drive is in fault state)
    write_controlword(slave, 0x0080)
    time.sleep(0.2)

    # Shutdown (Ready to Switch On)
    write_controlword(slave, 0x0006)
    time.sleep(0.2)
    print(f"  After shutdown: 0x{read_statusword(slave):04X}")

    # Switch On
    write_controlword(slave, 0x0007)
    time.sleep(0.2)
    print(f"  After switch on: 0x{read_statusword(slave):04X}")

    # Enable Operation
    write_controlword(slave, 0x000F)
    time.sleep(0.2)
    sw = read_statusword(slave)
    print(f"  After enable operation: 0x{sw:04X}")

    if not (sw & 0x04):  # bit 2 = operation enabled
        raise RuntimeError(f"Drive not enabled! Statusword: 0x{sw:04X}")

    print("Drive enabled successfully.")


def set_profile_position_mode(slave):
    """Set mode of operation to Profile Position Mode (mode 1)."""
    print("Setting Profile Position Mode...")

    slave.sdo_write(0x6060, 0, (1).to_bytes(1, byteorder="little", signed=True))
    time.sleep(0.2)

    data = slave.sdo_read(0x6061, 0)
    mode_display = int.from_bytes(data, byteorder="little", signed=True)

    if mode_display != 1:
        raise RuntimeError(f"Failed to set Profile Position Mode (got mode {mode_display})")

    print(f"  Mode of operation display: {mode_display}")
    print(f"  Current position: {read_actual_position(slave)}")


def homing(slave):
    """
    Software homing: use current position as 12 o'clock reference.
    Make sure the hand is at 12 o'clock before running the script.
    """
    print("Starting homing...")

    set_profile_position_mode(slave)

    home_offset = read_actual_position(slave)
    print(f"  Current position: {home_offset} (set as 12 o'clock)")

    return home_offset


def move_to_position(slave, target_position, home_offset=0):
    """Move to absolute target position using Profile Position Mode."""
    actual_target = home_offset + target_position
    print(f"  Moving to position {target_position} (absolute: {actual_target})...")

    # Write target position (0x607A)
    slave.sdo_write(0x607A, 0, int(actual_target).to_bytes(4, byteorder="little", signed=True))

    # Trigger new set-point: set bit 4 (new set-point), keep bits 0-3
    write_controlword(slave, 0x001F)  # bit 4 = new set-point
    time.sleep(0.05)
    # Reset bit 4 to allow next trigger
    write_controlword(slave, 0x000F)

    # Wait for target reached
    if wait_target_reached(slave):
        print(f"  Target reached. Actual position: {read_actual_position(slave)}")
    else:
        print(f"  Actual position: {read_actual_position(slave)}")


def move_to_clock(slave, hour, home_offset=0):
    """Move clock hand to the specified hour position."""
    target = CLOCK_POSITION[hour]
    print(f"\n>>> Moving clock hand to {hour}:00 (position {target})")
    move_to_position(slave, target, home_offset)


def main():
    # Clock sequence: 3 -> 6 -> 9 -> 6 -> 3 -> 12
    sequence = [3, 6, 9, 6, 3, 12]

    print("=" * 50)
    print("RASCL Clock - PySOEM Motion Control")
    print(f"Sequence: {' -> '.join(str(h) for h in sequence)}")
    print("=" * 50)

    master = connect_master()
    slave = master.slaves[0]
    print(f"Slave: {slave.name}")

    try:
        enable_drive(slave)
        home_offset = homing(slave)

        print("\n--- Starting clock sequence ---")
        for hour in sequence:
            move_to_clock(slave, hour, home_offset)
            time.sleep(1.0)  # pause between moves

        print("\n--- Sequence complete ---")
        print(f"Final position: {read_actual_position(slave)}")

    finally:
        # Disable drive before closing
        write_controlword(slave, 0x0006)  # Shutdown
        master.close()
        print("Connection closed.")


if __name__ == "__main__":
    main()

