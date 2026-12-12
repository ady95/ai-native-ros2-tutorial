"""파라미터로 동작을 바꾸는 하트비트 발행 노드."""
from param_launch_demo.logic import check_message, format_beat
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class Heartbeat(Node):

    def __init__(self):
        super().__init__('heartbeat')
        self.declare_parameter('robot_name', 'robot')
        self.declare_parameter('message', 'alive')
        self.declare_parameter(
            'rate_hz', 1.0,
            ParameterDescriptor(
                description='발행 주기(Hz)',
                floating_point_range=[FloatingPointRange(from_value=0.1, to_value=50.0)]))

        self.count = 0
        self.pub = self.create_publisher(String, 'heartbeat', 10)
        self.timer = self.create_timer(1.0 / self.rate_hz, self.on_timer)
        # 값을 바꾸기 전에 검사하고, 바뀐 뒤에 타이머를 다시 만든다
        self.add_on_set_parameters_callback(self.validate)
        self.add_post_set_parameters_callback(self.apply)
        self.get_logger().info(
            f'robot_name={self.robot_name} message={self.message} rate_hz={self.rate_hz}')

    @property
    def robot_name(self):
        return self.get_parameter('robot_name').value

    @property
    def message(self):
        return self.get_parameter('message').value

    @property
    def rate_hz(self):
        return self.get_parameter('rate_hz').value

    def validate(self, params):
        for p in params:
            if p.name == 'message':
                ok, reason = check_message(p.value)
                if not ok:
                    return SetParametersResult(successful=False, reason=reason)
        return SetParametersResult(successful=True)

    def apply(self, params):
        if any(p.name == 'rate_hz' for p in params):
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = self.create_timer(1.0 / self.rate_hz, self.on_timer)
            self.get_logger().info(f'rate_hz 변경 → {self.rate_hz}')

    def on_timer(self):
        self.count += 1
        self.pub.publish(String(data=format_beat(self.robot_name, self.message, self.count)))


def main():
    rclpy.init()
    node = Heartbeat()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C 또는 launch 종료 신호
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
