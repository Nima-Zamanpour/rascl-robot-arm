"""
Test: move in steps of 1 hour (current COUNTS_PER_REV / 12) and report position.
Watch the motor and note which step reaches which clock position.
"""
import pysoem
import time

IFACE = "enx3c18a0256deb"
COUNTS_PER_REV = 1296000  # measured: 1080000 counts = 300°, so 360° = 1296000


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

    start = int.from_bytes(slave.sdo_read(0x6064, 0), "little", signed=True)
    print(f"Start position (12 o'clock): {start}")
    print(f"Will move in 12 steps of {COUNTS_PER_REV // 12} counts each.")
    print("Watch the motor and note where each step lands.\n")

    pos = start
    for hour in range(1, 13):
        pos = start + (COUNTS_PER_REV * hour // 12)
        slave.sdo_write(0x607A, 0, int(pos).to_bytes(4, "little", signed=True))
        slave.sdo_write(0x6040, 0, (0x001F).to_bytes(2, "little"))
        time.sleep(0.05)
        slave.sdo_write(0x6040, 0, (0x000F).to_bytes(2, "little"))

        # Wait for target
        for _ in range(200):
            sw = int.from_bytes(slave.sdo_read(0x6041, 0), "little")
            if sw & (1 << 10):
                break
            time.sleep(0.05)

        actual = int.from_bytes(slave.sdo_read(0x6064, 0), "little", signed=True)
        print(f"  Step {hour:2d}: target={pos}, actual={actual}, moved={actual - start} counts")
        input(f"  Press Enter to continue (this should be {hour} o'clock)...")

    print(f"\nFull revolution: {pos - start} counts")
    print("If the hand is back at 12, COUNTS_PER_REV = 1080000 is correct.")

    slave.sdo_write(0x6040, 0, (0x0006).to_bytes(2, "little"))
    master.close()
    print("Done.")


if __name__ == "__main__":
    main()
