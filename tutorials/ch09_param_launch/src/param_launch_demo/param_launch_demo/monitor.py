"""하트비트가 끊겼는지 감시하는 노드."""
from param_launch_demo.logic import is_stale
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Monitor(Node):

    def __init__(self):
        super().__init__('monitor')
        self.declare_parameter('timeout_s', 3.0)
        self.last = None
        self.state = None
        self.create_subscription(String, 'heartbeat', self.on_beat, 10)
        self.pub = self.create_publisher(String, 'status', 10)
        self.create_timer(0.5, self.on_check)

    def on_beat(self, msg):
        self.last = self.get_clock().now().nanoseconds / 1e9

    def on_check(self):
        now = self.get_clock().now().nanoseconds / 1e9
        timeout = self.get_parameter('timeout_s').value
        state = 'STALE' if is_stale(self.last, now, timeout) else 'OK'
        if state != self.state:
            self.get_logger().info(f'상태 {self.state} → {state}')
            self.state = state
        self.pub.publish(String(data=state))


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C 또는 launch 종료 신호
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
