"""
Test script: move motor by 360000 counts and observe physical rotation.
This helps determine the actual COUNTS_PER_REV for your motor.
"""
import pysoem
import time

IFACE = "robot_interface"
TEST_COUNTS = 360000  # move this many counts, observe how far it turns


def main():
    master = pysoem.Master()
    master.open(IFACE)
    master.config_init()
    master.config_map()
    master.state = pysoem.PREOP_STATE
    master.write_state()
    time.sleep(0.5)
    master.state_check(pysoem.PREOP_STATE, timeout=5_000_000)

    slave = master.slaves[0]
    print(f"Slave: {slave.name}")

    # Enable drive
    slave.sdo_write(0x6040, 0, (0x0080).to_bytes(2, "little"))
    time.sleep(0.1)
    slave.sdo_write(0x6040, 0, (0x0006).to_bytes(2, "little"))
    time.sleep(0.1)
    slave.sdo_write(0x6040, 0, (0x0007).to_bytes(2, "little"))
    time.sleep(0.1)
    slave.sdo_write(0x6040, 0, (0x000F).to_bytes(2, "little"))
    time.sleep(0.2)

    # Set Profile Position Mode
    slave.sdo_write(0x6060, 0, (1).to_bytes(1, "little", signed=True))
    time.sleep(0.1)

    # Read start position
    start = int.from_bytes(slave.sdo_read(0x6064, 0), "little", signed=True)
    print(f"Start position: {start}")
    print(f"Moving {TEST_COUNTS} counts... watch the motor!")

    # Move
    target = start + TEST_COUNTS
    slave.sdo_write(0x607A, 0, target.to_bytes(4, "little", signed=True))
    slave.sdo_write(0x6040, 0, (0x001F).to_bytes(2, "little"))
    time.sleep(0.05)
    slave.sdo_write(0x6040, 0, (0x000F).to_bytes(2, "little"))

    # Wait for completion
    for _ in range(200):  # max 10 seconds
        sw = int.from_bytes(slave.sdo_read(0x6041, 0), "little")
        if sw & (1 << 10):
            break
        time.sleep(0.05)

    end = int.from_bytes(slave.sdo_read(0x6064, 0), "little", signed=True)
    print(f"End position: {end}")
    print(f"Moved: {end - start} counts")
    print()
    print("=== Now observe: how many degrees did the motor turn? ===")
    print("If it turned exactly 1 revolution (360°), COUNTS_PER_REV = 360000")
    print("If it turned 2 revolutions, COUNTS_PER_REV = 180000")
    print("If it turned half a revolution (180°), COUNTS_PER_REV = 720000")

    # Shutdown
    slave.sdo_write(0x6040, 0, (0x0006).to_bytes(2, "little"))
    master.close()
    print("\nDone.")


if __name__ == "__main__":
    main()
