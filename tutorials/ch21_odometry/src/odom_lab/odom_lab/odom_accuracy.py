"""정해진 경로를 주행하며 오도메트리를 Gazebo 참값(ground truth)과 비교한다.

사전 실행: run_odom_accuracy.sh가 TurtleBot3 Gazebo, 참값 브리지(/ground_truth), wheel_odom을 띄운다.
사용법:   ros2 run odom_lab odom_accuracy --ros-args -p pattern:=square -p repeat:=3 -p use_sim_time:=true
결과:     JSON을 표준 출력으로 낸다.
"""
import json
import math

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from odom_lab.kinematics import error, relative, yaw_from_quat


def plan(pattern, repeat, v, w):
    """(선속도, 각속도, 시간) 구간 목록을 만든다."""
    if pattern == 'line':
        one = [(v, 0.0, 2.0 / v)]
    elif pattern == 'spin':
        one = [(0.0, w, 2 * math.pi / w)]
    elif pattern == 'square':
        one = [(v, 0.0, 1.0 / v), (0.0, w, (math.pi / 2) / w)] * 4
    else:
        raise ValueError(f'unknown pattern: {pattern}')
    return one * repeat


class OdomAccuracy(Node):
    def __init__(self):
        super().__init__('odom_accuracy')
        self.pattern = self.declare_parameter('pattern', 'square').value
        self.repeat = self.declare_parameter('repeat', 1).value
        self.v = self.declare_parameter('linear_speed', 0.2).value
        self.w = self.declare_parameter('angular_speed', 0.5).value
        # Pose_V → TFMessage 변환에서 엔티티 이름이 빠지므로(child_frame_id가 빈 문자열)
        # 이름 대신 순서로 고른다. 빈 월드에서 첫 번째 항목이 로봇 모델 자체다.
        self.truth_index = self.declare_parameter('truth_index', 0).value
        self.latest = {}
        self.path = {'odom': 0.0, 'truth': 0.0}
        self.prev = {}
        self.pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom('odom'), 10)
        self.create_subscription(Odometry, 'wheel_odom', self.on_odom('wheel_odom'), 10)
        # 22장 센서 융합 결과(robot_localization). 없으면 비교에서 빠진다
        self.create_subscription(Odometry, 'odometry/filtered', self.on_odom('ekf'), 10)
        self.create_subscription(TFMessage, 'ground_truth', self.on_truth, 10)

    def on_odom(self, key):
        def cb(msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.store(key, (p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w)))
        return cb

    def on_truth(self, msg):
        if len(msg.transforms) > self.truth_index:
            t = msg.transforms[self.truth_index].transform
            p, q = t.translation, t.rotation
            self.store('truth', (p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w)))

    def store(self, key, pose):
        if key in self.path and key in self.prev:
            self.path[key] += math.dist(pose[:2], self.prev[key][:2])
        self.prev[key] = pose
        self.latest[key] = pose

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def hold(self, v, w, sec):
        end = self.now() + sec
        while self.now() < end:
            m = TwistStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_footprint'
            m.twist.linear.x, m.twist.angular.z = v, w
            self.pub.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    n = OdomAccuracy()
    while not {'odom', 'truth'} <= n.latest.keys() or n.now() == 0.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.hold(0.0, 0.0, 1.0)
    start = dict(n.latest)
    n.path = {k: 0.0 for k in n.path}
    segments = plan(n.pattern, n.repeat, n.v, n.w)
    for v, w, sec in segments:
        n.hold(v, w, sec)
    n.hold(0.0, 0.0, 2.0)   # TurtleBot3 Gazebo는 명령이 끊겨도 마지막 속도를 유지하므로 정지 명령을 보낸다

    truth = relative(start['truth'], n.latest['truth'])
    out = {'pattern': n.pattern, 'repeat': n.repeat,
           'cmd_distance_m': round(sum(v * s for v, _, s in segments), 2),
           'truth_path_m': round(n.path['truth'], 3),
           'truth_final': [round(c, 3) for c in truth[:2]] + [round(math.degrees(truth[2]), 1)]}
    for key in ('odom', 'wheel_odom', 'ekf'):
        if key not in start:
            continue
        est = relative(start[key], n.latest[key])
        pos, yaw = error(est, truth)
        out[key] = {'final': [round(c, 3) for c in est[:2]] + [round(math.degrees(est[2]), 1)],
                    'pos_err_m': round(pos, 3), 'yaw_err_deg': round(yaw, 1),
                    'err_per_m_pct': round(100 * pos / max(n.path['truth'], 1e-6), 2)}
    print(json.dumps(out, ensure_ascii=False))
    n.destroy_node()
    rclpy.try_shutdown()
