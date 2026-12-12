"""명령줄 숫자들을 서비스로 보내고 응답을 출력하는 클라이언트 (비동기 호출)."""
import sys

import rclpy
from rclpy.node import Node
from tutorial_interfaces.srv import ComputeStats


def main():
    rclpy.init()
    node = Node('stats_client')
    client = node.create_client(ComputeStats, 'compute_stats')
    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error('compute_stats 서비스가 없습니다')
        rclpy.shutdown()
        sys.exit(1)
    request = ComputeStats.Request(values=[float(v) for v in sys.argv[1:]])
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    res = future.result()
    if res is None:
        node.get_logger().error('응답 시간 초과')
    else:
        print(f'success={res.success} message={res.message} '
              f'mean={res.mean:.3f} min={res.min:.3f} max={res.max:.3f}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
