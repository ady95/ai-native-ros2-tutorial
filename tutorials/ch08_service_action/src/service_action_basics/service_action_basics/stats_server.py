"""숫자 목록의 통계를 계산해 주는 서비스 서버."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from service_action_basics.stats import compute_stats
from tutorial_interfaces.srv import ComputeStats


class StatsServer(Node):

    def __init__(self):
        super().__init__('stats_server')
        self.srv = self.create_service(ComputeStats, 'compute_stats', self.on_request)

    def on_request(self, request, response):
        ok, message, mean, lo, hi = compute_stats(list(request.values))
        response.success, response.message = ok, message
        response.mean, response.min, response.max = mean, lo, hi
        self.get_logger().info(f'요청 {len(request.values)}개 → {message}')
        return response


def main():
    rclpy.init()
    node = StatsServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
