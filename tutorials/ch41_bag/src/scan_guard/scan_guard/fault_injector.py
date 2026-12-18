"""41-3: /scan → /scan_in 사이에서 장애를 일으키는 중계 노드.

fault 파라미터
  none     그대로 전달
  drop     구간 동안 전달하지 않는다 (센서 끊김)
  delay    구간 동안 delay_s 늦게 전달한다 (헤더 시각은 원래 값 = 늦게 도착한 옛 데이터)
  frame    구간 동안 frame_id를 TF에 없는 이름으로 바꾼다 (설정 실수)
  phantom  구간 동안 정면 ±15°에 0.3 m 가짜 장애물을 넣는다 (센서 오염)
구간은 첫 메시지를 받은 시뮬레이션 시각부터 start_s 뒤, duration_s 동안.
"""
from collections import deque
import math

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

FAULTS = ('none', 'drop', 'delay', 'frame', 'phantom')


class FaultInjector(Node):

    def __init__(self):
        super().__init__('fault_injector')
        self.fault = self.declare_parameter('fault', 'none').value
        # 명령줄의 60과 60.0을 모두 받는다 (60은 정수 파라미터로 해석된다)
        num = ParameterDescriptor(dynamic_typing=True)
        self.start_s = float(self.declare_parameter('start_s', 60.0, num).value)
        self.duration_s = float(self.declare_parameter('duration_s', 10.0, num).value)
        self.delay_s = float(self.declare_parameter('delay_s', 0.5, num).value)
        if self.fault not in FAULTS:
            raise ValueError(f'fault must be one of {FAULTS}')
        self.t0 = None
        self.queue = deque()
        self.pub = self.create_publisher(LaserScan, 'scan_in', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.01, self.flush)
        self.get_logger().info(
            f'fault={self.fault} start={self.start_s}s duration={self.duration_s}s')

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def active(self):
        if self.t0 is None or self.fault == 'none':
            return False
        dt = self.now_s() - self.t0
        return self.start_s <= dt < self.start_s + self.duration_s

    def on_scan(self, msg):
        if self.t0 is None:
            self.t0 = self.now_s()
        if not self.active():
            self.pub.publish(msg)
            return
        if self.fault == 'drop':
            return
        if self.fault == 'delay':
            self.queue.append((self.now_s() + self.delay_s, msg))
            return
        if self.fault == 'frame':
            msg.header.frame_id = 'laser_link'
        elif self.fault == 'phantom':
            n = len(msg.ranges)
            width = int(math.radians(15) / msg.angle_increment)
            ranges = list(msg.ranges)
            for i in list(range(0, width + 1)) + list(range(n - width, n)):
                ranges[i] = 0.3            # TurtleBot3 LDS: 0 rad = 정면, 0~2π
            msg.ranges = ranges
        self.pub.publish(msg)

    def flush(self):
        now = self.now_s()
        while self.queue and self.queue[0][0] <= now:
            self.pub.publish(self.queue.popleft()[1])


def main():
    rclpy.init()
    node = FaultInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
