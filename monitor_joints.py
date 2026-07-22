import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor_node')
        self.sub = self.create_subscription(JointState, '/joint_states', self.callback, 10)
        self.last_print = self.get_clock().now()

    def callback(self, msg):
        now = self.get_clock().now()
        if (now - self.last_print).nanoseconds > 500_000_000:
            pos = [round(p, 4) for p in msg.position]
            self.get_logger().info(f"Joints: {list(zip(msg.name, pos))}")
            self.last_print = now

def main():
    rclpy.init()
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()

if __name__ == '__main__':
    main()
