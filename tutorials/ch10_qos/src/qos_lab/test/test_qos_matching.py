"""실제 rclpy 발행자·구독자를 만들어 QoS 조합별로 메시지가 오는지 확인한다."""
import time

import pytest
from qos_lab.profiles import make_qos
import rclpy
from rclpy.event_handler import SubscriptionEventCallbacks
from std_msgs.msg import String


@pytest.fixture(scope='module')
def node():
    rclpy.init()
    n = rclpy.create_node('qos_matching_test')
    yield n
    n.destroy_node()
    rclpy.shutdown()


def exchange(node, topic, pub_qos, sub_qos, publish_before_sub=False):
    """메시지 5개를 보내고 구독자가 받은 수와 QoS 불일치 이벤트 수를 돌려준다."""
    got, incompatible = [], []
    pub = node.create_publisher(String, topic, pub_qos)
    if publish_before_sub:
        for i in range(5):
            pub.publish(String(data=str(i)))
    sub = node.create_subscription(
        String, topic, lambda m: got.append(m.data), sub_qos,
        event_callbacks=SubscriptionEventCallbacks(
            incompatible_qos=lambda e: incompatible.append(e)))
    end = time.monotonic() + 2.0
    while time.monotonic() < end:
        if not publish_before_sub:
            pub.publish(String(data='x'))
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    node.destroy_publisher(pub)
    return len(got), len(incompatible)


def test_reliable_to_best_effort_works(node):
    got, bad = exchange(node, 'qos_t1', make_qos('reliable'), make_qos('best_effort'))
    assert got > 0 and bad == 0


def test_best_effort_to_reliable_gets_nothing(node):
    got, bad = exchange(node, 'qos_t2', make_qos('best_effort'), make_qos('reliable'))
    assert got == 0 and bad > 0


def test_late_subscriber_gets_history_only_with_transient_local(node):
    latched = make_qos('reliable', 'transient_local', depth=5)
    got, _ = exchange(node, 'qos_t3', latched, make_qos('reliable', 'transient_local'),
                      publish_before_sub=True)
    assert got == 5
    got, _ = exchange(node, 'qos_t4', latched, make_qos('reliable', 'volatile'),
                      publish_before_sub=True)
    assert got == 0
