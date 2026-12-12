"""사용자 정의 메시지 RobotStatus를 1 Hz로 발행하는 노드."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tutorial_interfaces.msg import RobotStatus


class StatusPublisher(Node):

    def __init__(self):
        super().__init__('status_publisher')
        self.robot_name = self.declare_parameter('robot_name', 'ur5e').value
        self.battery = 100.0
        self.pub = self.create_publisher(RobotStatus, 'robot_status', 10)
        self.timer = self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        self.battery = max(0.0, self.battery - 0.5)
        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.robot_name = self.robot_name
        msg.mode = RobotStatus.MODE_IDLE if self.battery > 20.0 else RobotStatus.MODE_ERROR
        msg.battery_percent = self.battery
        msg.joint_temperatures = [35.0, 36.5, 34.2, 33.0, 32.8, 31.9]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = StatusPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
