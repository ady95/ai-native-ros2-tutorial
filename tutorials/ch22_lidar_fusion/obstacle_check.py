#!/usr/bin/env python3
"""obstacle_distance 노드를 Gazebo 참값으로 검증한다.

빈 월드의 x = 2.0 m에 한 변 0.5 m 상자를 두면 상자 앞면은 x = 1.75 m다.
LiDAR가 재야 할 거리 = 1.75 - (로봇 x + LiDAR 장착 위치 x). 로봇을 상자 쪽으로 천천히 몰며
노드가 낸 거리와 이 계산값을 비교하고, STOP 구역이 되면 멈춘다.
멈춘 이유는 stopped_by에 남긴다(STOP: 노드의 판정, limit: STOP이 오지 않아 LIMIT_X에서 강제 정지).
사전 실행: run_obstacle_check.sh
"""
import json
import math
import statistics

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

BOX_FRONT_X = 1.75
SPEED = 0.15
# STOP이 끝내 오지 않을 때의 안전 한계(로봇 x). 이때 기대 거리는 0.194 m로 STOP 경계 0.3 m보다 충분히 안쪽이다.
# 처음 값 1.5는 기대 거리 0.314 m라, STOP보다 먼저 측정을 끝내 버리는 일이 있었다(22-3)
LIMIT_X = 1.62


class Check(Node):
    def __init__(self):
        super().__init__('obstacle_check')
        self.dist = None
        self.zone = None
        self.truth_x = None
        self.changes = []   # 구역 전환. 반복문이 아니라 콜백에서 남겨 빠른 전환도 놓치지 않는다
        self.create_subscription(Float32, 'obstacle/distance', self.on_dist, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'obstacle/zone', self.on_zone, latched)
        self.create_subscription(TFMessage, 'ground_truth', self.on_truth, 10)
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def on_dist(self, m):
        self.dist = m.data

    def on_zone(self, m):
        if self.zone is not None and m.data != self.zone:
            self.changes.append({'zone': m.data, 'measured_m': round(self.dist, 3)
                                 if self.dist is not None else None})
        self.zone = m.data

    def on_truth(self, m):
        if m.transforms:   # 이름이 빠져 오므로 첫 항목(로봇 모델)을 쓴다(21-3)
            self.truth_x = m.transforms[0].transform.translation.x

    def send(self, v):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x = v
        self.pub.publish(m)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9


def main():
    rclpy.init()
    n = Check()
    while n.dist is None or n.truth_x is None or n.zone is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    lidar_x = None
    while lidar_x is None:
        rclpy.spin_once(n, timeout_sec=0.1)
        try:
            lidar_x = n.tf.lookup_transform('base_footprint', 'base_scan',
                                            rclpy.time.Time()).transform.translation.x
        except Exception:  # noqa: BLE001
            pass

    def expected():
        return BOX_FRONT_X - (n.truth_x + lidar_x)

    out = {'lidar_offset_x_m': round(lidar_x, 3), 'start_zone': n.zone,
           'start_measured_m': round(n.dist, 3), 'start_expected_m': round(expected(), 3)}
    errors, samples = [], []
    n.changes.clear()
    next_sample = n.now()
    while n.zone != 'STOP' and n.truth_x < LIMIT_X:
        n.send(SPEED)
        rclpy.spin_once(n, timeout_sec=0.02)
        if math.isfinite(n.dist):
            errors.append(n.dist - expected())
        if n.now() >= next_sample:
            samples.append([round(expected(), 3), round(n.dist, 3)])
            next_sample += 2.0
    stop_measured, stop_x = n.dist, n.truth_x
    stopped_by = 'STOP' if n.zone == 'STOP' else 'limit'
    if not errors:
        raise SystemExit('측정값이 없습니다. 같은 ROS_DOMAIN_ID에 다른 시뮬레이션이 떠 있지 않은지 확인하세요')
    for _ in range(40):   # 정지 명령. TurtleBot3 Gazebo는 마지막 속도를 유지한다(13-3)
        n.send(0.0)
        rclpy.spin_once(n, timeout_sec=0.05)
    out.update({
        'stopped_by': stopped_by,
        'zone_changes': n.changes,
        'samples_expected_vs_measured': samples,
        'error_mean_mm': round(1000 * statistics.mean(errors), 1),
        'error_sd_mm': round(1000 * statistics.pstdev(errors), 1),
        'error_max_abs_mm': round(1000 * max(abs(e) for e in errors), 1),
        'n_samples': len(errors),
        'stop_measured_m': round(stop_measured, 3),
        'travel_after_stop_cmd_mm': round(1000 * (n.truth_x - stop_x), 1),
        'final_measured_m': round(n.dist, 3),
        'final_expected_m': round(expected(), 3),
    })
    print(json.dumps(out, ensure_ascii=False))
    n.destroy_node()
    rclpy.try_shutdown()
    if stopped_by != 'STOP':
        raise SystemExit('STOP 판정을 받지 못하고 안전 한계에서 멈췄습니다')


if __name__ == '__main__':
    main()
