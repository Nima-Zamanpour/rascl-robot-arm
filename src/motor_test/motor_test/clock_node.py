"""
ROS2 Node: Clock Motor Controller
Controls the RASCL clock hand via EtherCAT (PySOEM) using Profile Position Mode.
Accepts clock hour commands via a ROS2 topic or runs a predefined sequence.
"""
import os
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
import pysoem


IFACE = "robot_interface"  # Lab workstation interface name (USB dongle)
COUNTS_PER_REV = 1320000  # measured: one full revolution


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
    return IFACE

# Clock positions in encoder counts (absolute, relative to home)
CLOCK_POSITION = {
    12: 0,
    1: COUNTS_PER_REV // 12,
    2: COUNTS_PER_REV * 2 // 12,
    3: COUNTS_PER_REV * 3 // 12,    # 330000
    4: COUNTS_PER_REV * 4 // 12,
    5: COUNTS_PER_REV * 5 // 12,
    6: COUNTS_PER_REV * 6 // 12,    # 660000
    7: COUNTS_PER_REV * 7 // 12,
    8: COUNTS_PER_REV * 8 // 12,
    9: COUNTS_PER_REV * 9 // 12,    # 990000
    10: COUNTS_PER_REV * 10 // 12,
    11: COUNTS_PER_REV * 11 // 12,
}

MOVE_TIMEOUT = 10.0


class ClockController(Node):
    def __init__(self):
        super().__init__("clock_controller")

        # Parameters
        self.declare_parameter("interface", IFACE)
        self.declare_parameter("sequence", [3, 6, 9, 6, 3, 12])
        self.declare_parameter("auto_run", True)

        self.iface = self.get_parameter("interface").value
        # Auto-detect if using default and it doesn't exist
        if self.iface == IFACE and not os.path.exists(f"/sys/class/net/{self.iface}"):
            detected = detect_interface()
            self.iface = detected
        self.sequence = self.get_parameter("sequence").value
        self.auto_run = self.get_parameter("auto_run").value

        # Subscriber: receive clock hour commands
        self.subscription = self.create_subscription(
            Int32, "clock_target_hour", self.hour_callback, 10
        )

        # EtherCAT setup
        self.master = None
        self.slave = None
        self.home_offset = 0

        self.get_logger().info("Clock Controller node starting...")

        try:
            self.setup_ethercat()
            if self.auto_run:
                self.run_sequence()
        except Exception as e:
            self.get_logger().error(f"Setup failed: {e}")

    def setup_ethercat(self):
        """Initialize EtherCAT master and enable drive."""
        self.master = pysoem.Master()
        self.master.open(self.iface)

        num_slaves = self.master.config_init()
        if num_slaves <= 0:
            raise RuntimeError("No EtherCAT slaves found")

        self.get_logger().info(f"Found {num_slaves} slave(s)")

        self.master.config_map()
        self.master.state = pysoem.PREOP_STATE
        self.master.write_state()
        time.sleep(0.5)
        self.master.state_check(pysoem.PREOP_STATE, timeout=5_000_000)

        self.slave = self.master.slaves[0]
        self.get_logger().info(f"Slave: {self.slave.name}")

        self.enable_drive()
        self.homing()

    def read_statusword(self):
        data = self.slave.sdo_read(0x6041, 0)
        return int.from_bytes(data, byteorder="little")

    def write_controlword(self, value):
        self.slave.sdo_write(0x6040, 0, value.to_bytes(2, byteorder="little"))

    def read_actual_position(self):
        data = self.slave.sdo_read(0x6064, 0)
        return int.from_bytes(data, byteorder="little", signed=True)

    def wait_target_reached(self, timeout=MOVE_TIMEOUT):
        start = time.time()
        while time.time() - start < timeout:
            sw = self.read_statusword()
            if sw & (1 << 10):
                return True
            time.sleep(0.05)
        self.get_logger().warn(f"Target not reached within {timeout}s")
        return False

    def enable_drive(self):
        """CiA402 state machine: transition to Operation Enabled."""
        self.get_logger().info("Enabling drive...")

        self.write_controlword(0x0080)  # Fault reset
        time.sleep(0.2)
        self.write_controlword(0x0006)  # Shutdown
        time.sleep(0.2)
        self.write_controlword(0x0007)  # Switch on
        time.sleep(0.2)
        self.write_controlword(0x000F)  # Enable operation
        time.sleep(0.2)

        sw = self.read_statusword()
        if not (sw & 0x04):
            raise RuntimeError(f"Drive not enabled! Statusword: 0x{sw:04X}")

        self.get_logger().info("Drive enabled.")

    def homing(self):
        """Software homing: current position = 12 o'clock."""
        self.get_logger().info("Homing: current position set as 12 o'clock")

        # Set Profile Position Mode
        self.slave.sdo_write(0x6060, 0, (1).to_bytes(1, byteorder="little", signed=True))
        time.sleep(0.2)

        self.home_offset = self.read_actual_position()
        self.get_logger().info(f"Home offset: {self.home_offset}")

    def move_to_hour(self, hour):
        """Move clock hand to specified hour (1-12)."""
        if hour not in CLOCK_POSITION:
            self.get_logger().error(f"Invalid hour: {hour}")
            return

        target = self.home_offset + CLOCK_POSITION[hour]
        self.get_logger().info(f"Moving to {hour}:00 (target: {target})")

        self.slave.sdo_write(0x607A, 0, int(target).to_bytes(4, byteorder="little", signed=True))
        self.write_controlword(0x001F)
        time.sleep(0.05)
        self.write_controlword(0x000F)

        if self.wait_target_reached():
            actual = self.read_actual_position()
            self.get_logger().info(f"Reached {hour}:00 (actual: {actual})")
        else:
            self.get_logger().warn(f"Failed to reach {hour}:00")

    def run_sequence(self):
        """Run the predefined clock sequence."""
        self.get_logger().info(f"Running sequence: {self.sequence}")

        for hour in self.sequence:
            self.move_to_hour(hour)
            time.sleep(1.0)

        self.get_logger().info("Sequence complete.")

    def hour_callback(self, msg):
        """Callback for receiving clock hour commands via topic."""
        hour = msg.data
        self.get_logger().info(f"Received command: move to {hour}:00")
        self.move_to_hour(hour)

    def destroy_node(self):
        """Clean up EtherCAT on shutdown."""
        if self.slave:
            self.write_controlword(0x0006)  # Shutdown drive
        if self.master:
            self.master.close()
            self.get_logger().info("EtherCAT connection closed.")
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ClockController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
