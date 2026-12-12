"""Subscribe to /hello and warn when numbered messages are skipped."""

from hello_ros.hello_logic import count_skipped, parse_hello_number
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HelloSub(Node):
    """Node that counts greetings and reports skipped numbers."""

    def __init__(self):
        super().__init__('hello_sub')
        self._sub = self.create_subscription(
            String, 'hello', self._on_msg, 10)
        self._received = 0
        self._last_number = None

    def _on_msg(self, msg):
        self._received += 1
        number = parse_hello_number(msg.data)
        if number is None:
            self.get_logger().warn(
                f'Unparsable message: "{msg.data}" (count={self._received})')
            return
        skipped = count_skipped(self._last_number, number)
        if skipped > 0:
            self.get_logger().warn(
                f'Skipped {skipped} message(s): '
                f'{self._last_number} -> {number}')
        self._last_number = number
        self.get_logger().info(
            f'Received: "{msg.data}" (count={self._received})')


def main(args=None):
    rclpy.init(args=args)
    node = HelloSub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
