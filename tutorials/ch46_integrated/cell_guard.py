"""46장 독립 안전 감시(cell guard): 두 로봇을 함께 보고, 위험하면 멈춘다.

LLM·계획기·검증기·실행기와 무관하게 돈다. 39장 safety_monitor가 팔 하나만 봤다면, 여기서는
로봇팔(ROS 도메인 46)과 이동 로봇(도메인 47)을 한 프로세스에서 같이 본다.

규칙 (0.3초 앞을 예측해 판단)
  R1 공유 구역: 팔 공구 끝이 이동 로봇 중심 0.45 m 안, 높이 0.45 m 아래에 있는데 이동 로봇이 움직인다 → 둘 다 정지
  R2 출입 금지: 이동 로봇이 구역 C에 들어간다 → 이동 로봇 정지
  R3 과속: 이동 로봇 0.35 m/s 초과 → 이동 로봇 정지
이동 로봇 위치는 AMCL 추정(TF map → base_footprint)이다. 추정이 틀리면 R1·R2 판단도 그만큼 틀린다(46-3).
입력 확인: 팔 관절 상태·odom·위치 TF 중 하나라도 없거나 오래되면(STALE_S) 판단할 수 없으므로
  이동 로봇 명령을 막고 0을 보낸다. 입력이 돌아오면 다시 넘겨 준다(래치 아님). 기록에는 kind=input으로 남긴다.
  '오래됨'은 시뮬레이션 시간(/clock)으로 잰다. 벽시계로 재면 시뮬레이션이 느려질 때(RTF 0.2 등)
  정상 입력도 끊긴 것으로 보인다(46-3). /clock 자체가 벽시계로 CLOCK_STALE_S 넘게 끊겨도 입력 없음이다.
  실제 로봇에서는 --wall-clock으로 벽시계 기준을 쓴다.
멈추는 방법
  이동 로봇: Nav2가 내는 /cmd_vel을 /cmd_vel_safe로 넘겨 주는 관문이 이 노드다. 정지하면 0만 보낸다
  로봇팔: 제어기에 '지금 자리에 멈춰' 경로를 보낸다(39장과 같음)
한 번 멈추면 /cell_guard/reset(도메인 46의 Trigger 서비스)으로 풀 때까지 유지된다(래치).
한계(46-3)
  - 팔 명령은 이 노드를 거치지 않는다. 팔은 '멈춰' 경로를 보낼 수 있을 뿐, 다른 노드의 명령을 막지 못한다
  - 이 노드가 죽으면 /cmd_vel_safe가 끊긴다. Gazebo DiffDrive는 마지막 속도를 계속 유지한다

    python3 cell_guard.py [--log results/guard.jsonl]
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ch39_safety'))
from kinematics import tool_position  # noqa: E402

from cell import ZONE_C, inside  # noqa: E402

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
SHARED_R, SHARED_Z = 0.45, 0.45      # R1: 공유 구역(이동 로봇 중심 기준 반경, 높이)
MOVING_V, MOVING_W = 0.02, 0.10      # 이 이상이면 이동 로봇이 '움직이는 중'
MAX_V = 0.35                         # R3
PREDICT = 0.3                        # 몇 초 앞을 보고 판단할지
STALE_S = {'joint_states': 0.5, 'odom': 0.5, 'pose': 1.0}   # 이보다 오래 새 값이 없으면 입력 없음(시뮬레이션 s)
CLOCK_STALE_S = 2.0                  # /clock이 이만큼(벽시계 s) 안 오면 시뮬레이션 시각을 믿지 않는다
ARM_CMD = '/scaled_joint_trajectory_controller/joint_trajectory'


class Guard:
    def __init__(self, log_path, arm_domain=46, mobile_domain=47, wall_clock=False):
        self.log_path = log_path
        self.wall_clock = wall_clock
        self.sim_t, self.clock_seen = None, None    # 마지막 /clock 값(s)과 받은 벽시계 시각
        self.lock = threading.Lock()
        self.stopped = {'arm': None, 'mobile': None}     # 멈춘 이유
        self.q, self.qv = None, [0.0] * 6
        self.v, self.w = 0.0, 0.0
        self.seen = dict.fromkeys(STALE_S)      # 입력별 마지막 수신 시각(self.now() 기준)
        self.pose_stamp = None
        self.blind = []                          # 지금 없는 입력 목록
        self.ctx = {}
        self.nodes = {}
        for side, dom in (('arm', arm_domain), ('mobile', mobile_domain)):
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=dom)
            self.ctx[side] = ctx
            self.nodes[side] = Node(f'cell_guard_{side}', context=ctx)
        a, m = self.nodes['arm'], self.nodes['mobile']
        a.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.hold = a.create_publisher(JointTrajectory, ARM_CMD, 10)
        self.state_pub = a.create_publisher(String, '/cell_guard/state', 10)
        a.create_service(Trigger, '/cell_guard/reset', self.on_reset)
        a.create_timer(0.1, self.publish_state)
        m.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        m.create_subscription(Odometry, '/odom', self.on_odom, 20)
        if not wall_clock:
            m.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.safe = m.create_publisher(TwistStamped, '/cmd_vel_safe', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, m)
        m.create_timer(0.05, self.check)
        self.execs = []
        for side in ('arm', 'mobile'):
            ex = SingleThreadedExecutor(context=self.ctx[side])
            ex.add_node(self.nodes[side])
            self.execs.append(ex)

    # ---------- 입력 ----------
    def now(self):
        return time.monotonic() if self.wall_clock else self.sim_t

    def on_clock(self, msg):
        self.sim_t = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_seen = time.monotonic()

    def on_js(self, msg):
        pos, vel = dict(zip(msg.name, msg.position)), dict(zip(msg.name, msg.velocity))
        if all(j in pos for j in JOINTS):
            with self.lock:
                self.q = [pos[j] for j in JOINTS]
                self.qv = [vel.get(j, 0.0) for j in JOINTS]
                self.seen['joint_states'] = self.now()

    def on_odom(self, msg):
        self.v, self.w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        self.seen['odom'] = self.now()

    def on_cmd(self, msg):
        """Nav2의 속도 명령을 넘겨 준다. 정지 상태이거나 입력이 없으면 0으로 바꾼다."""
        if self.stopped['mobile'] or self.missing():
            msg.twist.linear.x = msg.twist.angular.z = 0.0
        self.safe.publish(msg)

    def mobile_pose(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:                      # 아직 위치 추정 전이거나 TF가 끊김
            return None
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        if stamp != self.pose_stamp:           # 같은 값만 남아 있으면 새 위치가 아니다
            self.pose_stamp = stamp
            self.seen['pose'] = self.now()
        t = tf.transform
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        return t.translation.x, t.translation.y, yaw

    def missing(self):
        if not self.wall_clock and (self.clock_seen is None
                                    or time.monotonic() - self.clock_seen > CLOCK_STALE_S):
            return ['clock']
        now = self.now()
        return [k for k, lim in STALE_S.items() if self.seen[k] is None or now - self.seen[k] > lim]

    # ---------- 판단 ----------
    def check(self):
        pose = self.mobile_pose()
        with self.lock:
            q, qv = self.q, self.qv
        lost = self.missing()
        if lost != self.blind:                 # 입력이 끊기거나 돌아온 순간만 기록
            self.blind = lost
            self.record('mobile', 'INPUT LOST: ' + ', '.join(lost) if lost else 'INPUT OK',
                        kind='input')
        if lost:                               # 판단할 수 없으면 움직이지 않는다
            self.safe.publish(self.zero())
            return
        x, y, yaw = pose
        ahead = (x + self.v * PREDICT * math.cos(yaw), y + self.v * PREDICT * math.sin(yaw))
        tool = tool_position([a + b * PREDICT for a, b in zip(q, qv)])
        moving = abs(self.v) > MOVING_V or abs(self.w) > MOVING_W
        near = math.dist(tool[:2], (x, y)) < SHARED_R and tool[2] < SHARED_Z
        if moving and near:
            self.stop('arm', f'R1 robot moving ({self.v:.2f} m/s) while arm tool is '
                      f'{math.dist(tool[:2], (x, y)):.2f} m from it')
            self.stop('mobile', 'R1 shared area')
        if inside(ahead, ZONE_C):
            self.stop('mobile', f'R2 entering zone C at ({ahead[0]:.2f}, {ahead[1]:.2f})')
        if abs(self.v) > MAX_V:
            self.stop('mobile', f'R3 speed {self.v:.2f} m/s')
        if self.stopped['mobile']:                         # Nav2가 조용해도 0을 계속 보낸다
            self.safe.publish(self.zero())
        if self.stopped['arm'] and max(abs(v) for v in qv) > 0.05:
            self.send_hold(q)

    def stop(self, side, why):
        if self.stopped[side]:
            return
        self.stopped[side] = why
        if side == 'arm' and self.q:
            self.send_hold(self.q)
        self.record(side, why)

    def record(self, side, why, kind='stop'):
        rec = {'t': round(time.time(), 2), 'kind': kind, 'side': side, 'why': why,
               'mobile_v': round(self.v, 3)}
        self.nodes['arm'].get_logger().warning(f'GUARD {kind.upper()} {side}: {why}')
        if self.log_path:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')

    def zero(self):
        z = TwistStamped()
        z.header.stamp = self.nodes['mobile'].get_clock().now().to_msg()
        return z

    def send_hold(self, q):
        traj = JointTrajectory(joint_names=JOINTS)
        traj.points = [JointTrajectoryPoint(positions=q, velocities=[0.0] * 6,
                                            time_from_start=Duration(nanosec=50_000_000))]
        self.hold.publish(traj)

    def on_reset(self, _, res):
        res.success = True
        res.message = f'cleared: {self.stopped}'
        self.stopped = {'arm': None, 'mobile': None}
        return res

    def publish_state(self):
        s = [f'{k} STOPPED: {v}' for k, v in self.stopped.items() if v]
        if self.blind:
            s.append('mobile BLOCKED: no ' + ', '.join(self.blind))
        self.state_pub.publish(String(data='; '.join(s) if s else 'OK'))

    def spin(self):
        threads = [threading.Thread(target=ex.spin, daemon=True) for ex in self.execs]
        for t in threads:
            t.start()
        try:
            while all(t.is_alive() for t in threads):
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
        for side in ('arm', 'mobile'):
            rclpy.try_shutdown(context=self.ctx[side])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', default='')
    ap.add_argument('--arm-domain', type=int, default=46)
    ap.add_argument('--mobile-domain', type=int, default=47)
    ap.add_argument('--wall-clock', action='store_true',
                    help='시뮬레이션 시간 대신 벽시계로 입력 신선도를 잰다(실제 로봇)')
    a = ap.parse_args()
    Guard(a.log, a.arm_domain, a.mobile_domain, a.wall_clock).spin()


if __name__ == '__main__':
    main()
