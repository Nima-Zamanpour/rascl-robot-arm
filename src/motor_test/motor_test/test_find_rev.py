"""
Find exact COUNTS_PER_REV:
Phase 1: Big steps (100000 counts) until you're close to start position.
Phase 2: Small steps (5000 counts) to fine-tune.
Type 'stop' when the hand is back at the starting position (12 o'clock).
Type 'small' to switch to small steps.
"""
import pysoem
import time

IFACE = "enx3c18a0256deb"
BIG_STEP = 100000
SMALL_STEP = 5000


def move_and_wait(slave, target):
    slave.sdo_write(0x607A, 0, int(target).to_bytes(4, "little", signed=True))
    slave.sdo_write(0x6040, 0, (0x001F).to_bytes(2, "little"))
    time.sleep(0.05)
    slave.sdo_write(0x6040, 0, (0x000F).to_bytes(2, "little"))
    for _ in range(200):
        sw = int.from_bytes(slave.sdo_read(0x6041, 0), "little")
        if sw & (1 << 10):
            break
        time.sleep(0.05)
    return int.from_bytes(slave.sdo_read(0x6064, 0), "little", signed=True)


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
    print(f"Start position: {start}")
    print(f"\nMark where the hand is now. Goal: turn one full revolution back to this spot.")
    print(f"Commands: Enter=move, 'small'=switch to small steps, 'stop'=done\n")

    pos = start
    step = BIG_STEP

    while True:
        total = pos - start
        user = input(f"  Moved: {total} counts | Step: {step} | [Enter/small/stop]: ")

        if user.strip().lower() == "stop":
            break
        elif user.strip().lower() == "small":
            step = SMALL_STEP
            print(f"  Switched to small steps ({SMALL_STEP} counts)")
            continue

        pos += step
        actual = move_and_wait(slave, pos)
        pos = actual

    total = pos - start
    print(f"\n{'='*50}")
    print(f"COUNTS_PER_REV = {total}")
    print(f"{'='*50}")
    print(f"\nUpdate pysoem_motion_test.py with this value.")

    slave.sdo_write(0x6040, 0, (0x0006).to_bytes(2, "little"))
    master.close()
    print("Done.")


if __name__ == "__main__":
    main()
