"""파라미터로 받은 이름에 주기적으로 인사하는 노드."""
from hello_py.greeting import make_greeting
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Greeter(Node):

    def __init__(self):
        super().__init__('greeter')
        self.declare_parameter('name', 'ROS 2')
        self.declare_parameter('period_s', 1.0)
        self.count = 0
        period = self.get_parameter('period_s').value
        self.timer = self.create_timer(period, self.on_timer)

    def on_timer(self):
        self.count += 1
        name = self.get_parameter('name').value
        self.get_logger().info(make_greeting(name, self.count))


def main():
    rclpy.init()
    node = Greeter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
