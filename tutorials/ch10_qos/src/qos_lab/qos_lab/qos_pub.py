"""QoS를 파라미터로 바꿔 가며 발행하는 노드."""
from qos_lab.profiles import make_qos
import rclpy
from rclpy.event_handler import PublisherEventCallbacks
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class QosPub(Node):

    def __init__(self):
        super().__init__('qos_pub')
        rel = self.declare_parameter('reliability', 'reliable').value
        dur = self.declare_parameter('durability', 'volatile').value
        depth = self.declare_parameter('depth', 10).value
        self.limit = self.declare_parameter('count', 0).value   # 0이면 계속 발행
        period = self.declare_parameter('period_s', 0.5).value

        events = PublisherEventCallbacks(incompatible_qos=self.on_incompatible)
        self.pub = self.create_publisher(
            String, 'qos_chatter', make_qos(rel, dur, depth), event_callbacks=events)
        self.n = 0
        self.timer = self.create_timer(period, self.on_timer)
        self.get_logger().info(f'발행 QoS: {rel}, {dur}, depth={depth}')

    def on_timer(self):
        if self.limit and self.n >= self.limit:
            self.timer.cancel()      # 다 보냈으면 발행만 멈추고 노드는 살아 있는다
            return
        self.n += 1
        self.pub.publish(String(data=f'msg {self.n}'))
        self.get_logger().info(f'보냄: msg {self.n}')

    def on_incompatible(self, event):
        self.get_logger().warn(
            f'QoS가 맞지 않는 구독자 발견 (누적 {event.total_count}, 정책 id {event.last_policy_kind})')


def main():
    rclpy.init()
    node = QosPub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
