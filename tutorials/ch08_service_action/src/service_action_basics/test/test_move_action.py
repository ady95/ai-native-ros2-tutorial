"""액션 서버의 성공·거부·취소를 실제 액션 통신으로 확인한다."""
import time

from action_msgs.msg import GoalStatus
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from service_action_basics.move_server import MoveServer
from tutorial_interfaces.action import MoveDistance


@pytest.fixture
def env():
    rclpy.init()
    server, node = MoveServer(), Node('test_move_client')
    executor = MultiThreadedExecutor()
    executor.add_node(server)
    executor.add_node(node)
    client = ActionClient(node, MoveDistance, 'move_distance')
    assert client.wait_for_server(timeout_sec=5.0)
    yield executor, client
    executor.shutdown()
    rclpy.shutdown()


def send(executor, client, distance, speed, feedback=None):
    future = client.send_goal_async(MoveDistance.Goal(distance_m=distance, speed_mps=speed),
                                    feedback_callback=feedback)
    executor.spin_until_future_complete(future, timeout_sec=5.0)
    return future.result()


def test_success_with_feedback(env):
    executor, client = env
    progress = []
    handle = send(executor, client, 0.5, 1.0, lambda m: progress.append(m.feedback.progress))
    assert handle.accepted
    result_future = handle.get_result_async()
    executor.spin_until_future_complete(result_future, timeout_sec=5.0)
    res = result_future.result()
    assert res.status == GoalStatus.STATUS_SUCCEEDED
    assert res.result.traveled_m == pytest.approx(0.5)
    assert len(progress) >= 4 and progress == sorted(progress)
    assert progress[-1] == pytest.approx(1.0)


@pytest.mark.parametrize('distance, speed', [(-1.0, 0.5), (1.0, 0.0), (1.0, 2.0)])
def test_invalid_goal_rejected(env, distance, speed):
    executor, client = env
    assert not send(executor, client, distance, speed).accepted


def test_cancel(env):
    executor, client = env
    handle = send(executor, client, 10.0, 0.5)
    start = time.monotonic()
    while time.monotonic() - start < 0.5:
        executor.spin_once(timeout_sec=0.05)
    cancel_future = handle.cancel_goal_async()
    executor.spin_until_future_complete(cancel_future, timeout_sec=5.0)
    result_future = handle.get_result_async()
    executor.spin_until_future_complete(result_future, timeout_sec=5.0)
    res = result_future.result()
    assert res.status == GoalStatus.STATUS_CANCELED
    assert 0.0 < res.result.traveled_m < 10.0
