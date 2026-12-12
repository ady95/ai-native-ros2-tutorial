"""두 좌표계 사이의 변환을 1초마다 조회해 출력한다.

ros2 run tf_practice frame_watcher --ros-args \
  -p target_frame:=odom -p source_frame:=base_scan -p query:=latest

query
  latest   가장 최근에 쌓인 변환 (rclpy.time.Time())
  now      지금 시각의 변환, 기다리지 않음 → 외삽 오류가 나기 쉽다
  now_wait 지금 시각의 변환, 최대 wait_s(기본 0.5 s) 기다림
"""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from tf_practice.geometry import quaternion_to_yaw


class FrameWatcher(Node):
    def __init__(self):
        super().__init__('frame_watcher')
        self.target = self.declare_parameter('target_frame', 'odom').value
        self.source = self.declare_parameter('source_frame', 'base_footprint').value
        self.query = self.declare_parameter('query', 'latest').value
        self.wait_s = self.declare_parameter('wait_s', 0.5).value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_timer(1.0, self.watch)

    def watch(self):
        when = Time() if self.query == 'latest' else self.get_clock().now()
        timeout = Duration(seconds=self.wait_s) if self.query == 'now_wait' else Duration()
        try:
            tf = self.buffer.lookup_transform(self.target, self.source, when, timeout)
        except TransformException as e:
            self.get_logger().warning(f'{type(e).__name__}: {e}')
            return
        p, q = tf.transform.translation, tf.transform.rotation
        stamp = Time.from_msg(tf.header.stamp).nanoseconds / 1e9
        self.get_logger().info(
            f'{self.target} -> {self.source}: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} '
            f'yaw={math.degrees(quaternion_to_yaw(q.x, q.y, q.z, q.w)):.1f}deg '
            f'dist={math.hypot(p.x, p.y):.3f} m stamp={stamp:.3f}')


def main():
    rclpy.init()
    node = FrameWatcher()
    # 다중 스레드 실행기: watch()가 변환을 기다리는 동안에도 /tf 수신 콜백이 돌아야 한다.
    # 단일 스레드(rclpy.spin)라면 기다리는 동안 수신이 멈춰 now_wait도 외삽 오류가 난다.
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
