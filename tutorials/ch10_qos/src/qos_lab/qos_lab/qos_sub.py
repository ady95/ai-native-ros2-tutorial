"""QoS를 파라미터로 바꿔 가며 구독하는 노드."""
from qos_lab.profiles import make_qos
import rclpy
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class QosSub(Node):

    def __init__(self):
        super().__init__('qos_sub')
        rel = self.declare_parameter('reliability', 'reliable').value
        dur = self.declare_parameter('durability', 'volatile').value
        depth = self.declare_parameter('depth', 10).value

        events = SubscriptionEventCallbacks(incompatible_qos=self.on_incompatible)
        self.create_subscription(
            String, 'qos_chatter', self.on_msg, make_qos(rel, dur, depth),
            event_callbacks=events)
        self.received = 0
        self.get_logger().info(f'구독 QoS: {rel}, {dur}, depth={depth}')

    def on_msg(self, msg):
        self.received += 1
        self.get_logger().info(f'받음: {msg.data} (누적 {self.received})')

    def on_incompatible(self, event):
        self.get_logger().warn(
            f'QoS가 맞지 않는 발행자 발견 (누적 {event.total_count}, 정책 id {event.last_policy_kind})')


def main():
    rclpy.init()
    node = QosSub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
