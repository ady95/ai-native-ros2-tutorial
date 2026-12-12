"""서비스 서버를 같은 프로세스에 띄우고 실제 요청을 보내 확인한다."""
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from service_action_basics.stats import compute_stats
from service_action_basics.stats_server import StatsServer
from tutorial_interfaces.srv import ComputeStats


def test_compute_stats_pure():
    assert compute_stats([1.0, 2.0, 6.0]) == (True, 'ok', 3.0, 1.0, 6.0)
    assert compute_stats([])[0] is False


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def call(values):
    server, node = StatsServer(), Node('test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(server)
    executor.add_node(node)
    client = node.create_client(ComputeStats, 'compute_stats')
    assert client.wait_for_service(timeout_sec=5.0)
    future = client.call_async(ComputeStats.Request(values=values))
    executor.spin_until_future_complete(future, timeout_sec=5.0)
    return future.result()


def test_service_roundtrip(ros):
    res = call([0.5, 1.5, 4.0])
    assert res.success and res.mean == pytest.approx(2.0)
    assert (res.min, res.max) == (0.5, 4.0)


def test_service_empty(ros):
    res = call([])
    assert not res.success and res.message == 'values is empty'
