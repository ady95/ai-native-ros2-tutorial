#!/usr/bin/env python3
"""43-4: 순찰 로봇의 상태를 /diagnostics로 내는 감시 노드.

검사 항목 (1초마다):
  scan   /scan_guarded 주기와 마지막 수신 뒤 경과 시간. frame_id가 TF에 있는지.
         지연: 스캔 헤더 시각이 가장 최근 /odom 헤더 시각보다 얼마나 뒤처졌는지
  odom   /odom 주기
  nav2   lifecycle_manager_navigation의 is_active 서비스 응답

실제 시간(벽시계) 기준으로 잰다. use_sim_time을 켜면 /clock(1 kHz) 구독만으로
파이썬 노드가 CPU 코어의 약 3/4을 쓰기 때문이다(43-1). RTF가 1에서 크게 벗어나는
환경이라면 기준값을 RTF에 맞게 바꿔야 한다.

사용법:
  python3 health_monitor.py
  ros2 topic echo /diagnostics   (또는 diag_logger.py로 상태 변화만 기록)
"""
from collections import deque
import time

from diagnostic_msgs.msg import DiagnosticStatus
from diagnostic_updater import Updater
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import yaml

OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR


class RateWatch:
    """최근 window초 동안 받은 메시지 수로 주기를, 마지막 수신 시각으로 끊김을 본다."""

    def __init__(self, expected_hz, window=2.0):
        self.expected, self.window = expected_hz, window
        self.stamps = deque()
        self.last = None
        self.frame = ''

    def tick(self, frame=''):
        now = time.monotonic()
        self.stamps.append(now)
        self.last, self.frame = now, frame

    def check(self, stat, name):
        now = time.monotonic()
        while self.stamps and now - self.stamps[0] > self.window:
            self.stamps.popleft()
        hz = len(self.stamps) / self.window
        age = None if self.last is None else now - self.last
        stat.add('rate_hz', f'{hz:.1f}')
        stat.add('age_s', 'never' if age is None else f'{age:.2f}')
        if age is None or age > 1.0:
            stat.summary(ERROR, f'{name}: no message for >1 s')
        elif hz < 0.5 * self.expected:
            stat.summary(WARN, f'{name}: {hz:.1f} Hz (expected {self.expected} Hz)')
        else:
            stat.summary(OK, f'{name}: {hz:.1f} Hz')
        return stat


class HealthMonitor(Node):
    def __init__(self):
        super().__init__('health_monitor')
        self.scan = RateWatch(10.0)
        self.odom = RateWatch(float(self.declare_parameter('odom_hz', 50.0).value))
        self.odom_stamp = None          # 가장 최근 /odom 헤더 시각(시뮬레이션 시각)
        self.lags = deque(maxlen=20)    # 스캔 헤더가 /odom보다 뒤처진 정도(초)
        self.create_subscription(LaserScan, 'scan_guarded', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav_cli = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.nav_active = None
        self.nav_future = None
        self.nav_sent = 0.0

        # 기동 직후에는 TF·토픽이 아직 다 오지 않아 ERROR가 나기 쉽다. 이 시간 동안은 WARN까지만 낸다
        self.grace_s = float(self.declare_parameter('startup_grace_s', 15.0).value)
        self.t_start = time.monotonic()

        self.updater = Updater(self, period=1.0)
        self.updater.setHardwareID('tb3_patrol')
        self.updater.add('scan', self.graced(self.check_scan))
        self.updater.add('odom', self.graced(lambda s: self.odom.check(s, '/odom')))
        self.updater.add('nav2', self.graced(self.check_nav))

    def graced(self, check):
        def run(stat):
            check(stat)
            if stat.level == ERROR and time.monotonic() - self.t_start < self.grace_s:
                stat.summary(WARN, 'starting up: ' + stat.message)
            return stat
        return run

    def on_odom(self, msg):
        self.odom.tick()
        self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_scan(self, msg):
        self.scan.tick(msg.header.frame_id)
        # /clock을 구독하지 않고도 지연을 본다: 같은 시뮬레이션 시계로 찍힌 /odom 헤더와 비교
        if self.odom_stamp is not None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.lags.append(self.odom_stamp - stamp)

    def check_scan(self, stat):
        self.scan.check(stat, '/scan_guarded')
        lag = max(self.lags) if self.lags else None
        stat.add('lag_s', 'n/a' if lag is None else f'{lag:.2f}')
        if stat.level == OK and lag is not None and lag > 0.3:
            stat.summary(WARN, f'/scan_guarded header {lag:.2f} s behind /odom')
        if self.scan.frame and stat.level == OK and self.scan.frame not in self.tf_frames():
            stat.summary(ERROR, f'/scan_guarded frame "{self.scan.frame}" not in TF')
        stat.add('frame_id', self.scan.frame)
        return stat

    def tf_frames(self):
        return set(yaml.safe_load(self.tf.all_frames_as_yaml()) or {})

    def check_nav(self, stat):
        # 서비스는 비동기로 부르고, 지난 호출의 답으로 판정한다(콜백 안에서 기다리지 않는다)
        now = time.monotonic()
        if self.nav_future is not None and self.nav_future.done():
            res = self.nav_future.result()
            self.nav_active = bool(res and res.success)
            self.nav_future = None
        elif self.nav_future is not None and now - self.nav_sent > 3.0:
            # 프로세스가 죽으면 답이 영영 오지 않는다. 기다리기만 하면 마지막 "active"가 남는다
            self.nav_cli.remove_pending_request(self.nav_future)
            self.nav_future = None
            self.nav_active = None
        if self.nav_future is None and self.nav_cli.service_is_ready():
            self.nav_future = self.nav_cli.call_async(Trigger.Request())
            self.nav_sent = now
        if self.nav_active is None:
            stat.summary(ERROR, 'nav2: lifecycle manager not responding')
        elif self.nav_active:
            stat.summary(OK, 'nav2: active')
        else:
            stat.summary(ERROR, 'nav2: not active')
        return stat


def main():
    rclpy.init()
    node = HealthMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
