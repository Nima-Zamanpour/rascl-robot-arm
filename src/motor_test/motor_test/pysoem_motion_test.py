import time
import pysoem


IFACE = "eth0"  # 之後改成你的 EtherCAT 網卡名稱

COUNTS_PER_REV = 360000  # 之後改成實際 encoder 一圈 counts


CLOCK_POSITION = {
    12: 0,
    3: COUNTS_PER_REV // 4,
    6: COUNTS_PER_REV // 2,
    9: COUNTS_PER_REV * 3 // 4,
}


def connect_master():
    master = pysoem.Master()
    master.open(IFACE)

    num_slaves = master.config_init()
    if num_slaves <= 0:
        raise RuntimeError("No EtherCAT slaves found")

    print(f"Found {num_slaves} slave(s)")
    return master


def enable_drive(slave):
    print("TODO: Enable CiA402 drive")
    # 之後會寫：
    # 0x6040 controlword = 0x0006
    # 0x6040 controlword = 0x0007
    # 0x6040 controlword = 0x000F


def homing(slave):
    print("TODO: Homing sequence")
    # 之後會寫：
    # 0x6060 mode of operation = 6  # Homing mode
    # trigger homing
    # wait until homing attained


def set_profile_position_mode(slave):
    print("TODO: Set Profile Position Mode")
    # 之後會寫：
    # 0x6060 mode of operation = 1


def move_to_position(slave, target_position):
    print(f"TODO: Move to position {target_position}")
    # 之後會寫：
    # 0x607A target position = target_position
    # 0x6040 controlword trigger new set-point


def move_to_time(slave, hour):
    target = CLOCK_POSITION[hour]
    print(f"Move clock hand to {hour}:00 -> target position {target}")
    move_to_position(slave, target)


def main():
    sequence = [3, 6, 9, 6, 3, 12]

    master = connect_master()
    slave = master.slaves[0]

    try:
        enable_drive(slave)
        homing(slave)
        set_profile_position_mode(slave)

        for hour in sequence:
            move_to_time(slave, hour)
            time.sleep(2)

    finally:
        master.close()


if __name__ == "__main__":
    main()

