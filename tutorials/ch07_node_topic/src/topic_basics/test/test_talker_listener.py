"""발행자와 구독자를 한 프로세스에서 띄워 메시지가 실제로 오가는지 확인한다."""
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from topic_basics.listener import Listener
from topic_basics.talker import Talker


def test_listener_receives_in_order():
    rclpy.init()
    try:
        talker, listener = Talker(), Listener()
        executor = SingleThreadedExecutor()
        executor.add_node(talker)
        executor.add_node(listener)
        deadline = time.monotonic() + 5.0
        while len(listener.received) < 3 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert len(listener.received) >= 3
        numbers = [int(s.split()[1]) for s in listener.received]
        assert numbers == sorted(numbers)
        assert all(s.startswith('hello ') for s in listener.received)
    finally:
        rclpy.shutdown()
