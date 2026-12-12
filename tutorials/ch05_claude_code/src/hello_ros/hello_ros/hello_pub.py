"""Publish "hello N" on /hello once per second."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HelloPub(Node):
    """Node that publishes an incrementing greeting."""

    def __init__(self):
        super().__init__('hello_pub')
        self._pub = self.create_publisher(String, 'hello', 10)
        self._count = 0
        self._timer = self.create_timer(1.0, self._on_timer)

    def _on_timer(self):
        self._count += 1
        msg = String()
        msg.data = f'hello {self._count}'
        self._pub.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')


def main(args=None):
    rclpy.init(args=args)
    node = HelloPub()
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
