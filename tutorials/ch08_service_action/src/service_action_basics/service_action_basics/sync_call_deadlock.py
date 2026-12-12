"""08-1 함정 재현: 콜백 안에서 동기 call()을 부르면 단일 스레드 실행기에서 멈춘다."""
import rclpy
from rclpy.node import Node
from tutorial_interfaces.srv import ComputeStats


class Deadlock(Node):

    def __init__(self):
        super().__init__('sync_call_deadlock')
        self.client = self.create_client(ComputeStats, 'compute_stats')
        self.timer = self.create_timer(1.0, self.on_timer)

    def on_timer(self):
        self.timer.cancel()
        self.get_logger().info('타이머 콜백에서 동기 call() 호출...')
        res = self.client.call(ComputeStats.Request(values=[1.0, 2.0]))  # 여기서 멈춘다
        self.get_logger().info(f'응답 mean={res.mean}')


def main():
    rclpy.init()
    rclpy.spin(Deadlock())


if __name__ == '__main__':
    main()
