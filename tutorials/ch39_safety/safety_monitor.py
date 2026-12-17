"""
39-3: LLM·계획기·실행기와 무관하게 도는 독립 안전 정지 노드.

/joint_states만 보고 판단하고, 위험하면 제어기에 '지금 자리에 멈춰'(hold) 경로를 보낸다.
계획 검증과 같은 장면(scene.py)을 쓰지만 한계는 더 느슨하다. 한 번 멈추면 래치된다:
/safety_monitor/reset 서비스로 풀기 전까지는 움직임이 생길 때마다 다시 멈춘다.
풀 때 팔이 이미 한계 밖이면 복구 모드가 된다: 위치 규칙은 쉬고 속도 상한만 절반으로 본다.

    python3 safety_monitor.py                    # 예측 0.2초 (기본)
    python3 safety_monitor.py --predict 0        # 지금 위치만 보고 판단
"""
import argparse
import json
import math
import time

from builtin_interfaces.msg import Duration
from kinematics import link_points, tool_position
import rclpy
from rclpy.node import Node
from scene import (FLOOR_Z, HEARTBEAT_TIMEOUT, KEEP_OUT, STOP_JOINT_SPEED, STOP_MIN_Z,
                   STOP_TCP_SPEED, in_box)
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
MOVING = 0.05                    # rad/s. 이보다 빠른 관절이 있으면 '움직이는 중'


def violation(q, v, tool_speed, scale=1.0):
    """규칙 위반 문장. 없으면 None. q는 지금(또는 예측) 관절각, v는 관절 속도.

    scale < 1이면 복구 모드: 속도 상한을 줄이고 위치 규칙은 보지 않는다.
    """
    fast = max(abs(x) for x in v)
    if fast > STOP_JOINT_SPEED * scale:
        return f'joint speed {fast:.2f} rad/s'
    if tool_speed > STOP_TCP_SPEED * scale:
        return f'tool speed {tool_speed:.2f} m/s'
    if scale < 1.0:
        return None
    return position_violation(q)


def position_violation(q):
    pts = link_points(q)
    low = min(p[2] for p in pts)
    if low < FLOOR_Z + STOP_MIN_Z:
        return f'arm {low - FLOOR_Z:.3f} m above table'
    for name, box in KEEP_OUT.items():
        if any(in_box(p, box) for p in pts):
            return f'arm inside {name}'
    return None


class SafetyMonitor(Node):

    def __init__(self, predict, heartbeat, log_path):
        super().__init__('safety_monitor')
        self.predict = predict
        self.heartbeat = heartbeat
        self.log_path = log_path
        self.stopped = None              # 멈춘 이유. None이면 정상
        self.recovery = False            # 한계 밖에서 풀었으면 True. 한계 안으로 들어오면 끝
        self.q = None
        self.event = None                # 측정용: 감지 시각, 정지까지의 기록
        self.last_beat = 0.0
        self.prev = None                 # (시각, 공구 끝 위치)
        self.hold = self.create_publisher(
            JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
        self.state = self.create_publisher(String, '/safety_monitor/state', 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_subscription(Empty, '/safety_monitor/heartbeat', self.on_beat, 10)
        self.create_service(Trigger, '/safety_monitor/reset', self.on_reset)
        self.create_timer(0.1, self.publish_state)

    def on_beat(self, _):
        self.last_beat = time.monotonic()

    def on_reset(self, _, res):
        self.recovery = self.q is not None and position_violation(self.q) is not None
        res.success = True
        res.message = f'cleared: {self.stopped}' + (' (recovery mode)' if self.recovery else '')
        self.stopped, self.event = None, None
        return res

    def publish_state(self):
        if self.stopped:
            text = f'STOPPED: {self.stopped}'
        else:
            text = 'RECOVERY' if self.recovery else 'OK'
        self.state.publish(String(data=text))

    def on_js(self, msg):
        now = time.monotonic()
        pos, vel = dict(zip(msg.name, msg.position)), dict(zip(msg.name, msg.velocity))
        if not all(j in pos for j in JOINTS):
            return
        q = self.q = [pos[j] for j in JOINTS]
        v = [vel.get(j, 0.0) for j in JOINTS]
        tool = tool_position(q)
        tool_speed = 0.0
        if self.prev and now > self.prev[0]:
            tool_speed = math.dist(tool, self.prev[1]) / (now - self.prev[0])
        self.prev = (now, tool)
        moving = max(abs(x) for x in v) > MOVING
        if self.event:
            self.track(now, q, v, tool)
        if self.stopped:                 # 래치: 풀기 전에는 움직임이 생기면 다시 멈춘다
            if moving and now - self.event['t_hold'] > 0.5:
                self.send_hold(q)
            return
        if self.recovery and position_violation(q) is None:
            self.recovery = False
        ahead = [a + b * self.predict for a, b in zip(q, v)]
        why = violation(ahead, v, tool_speed, 0.5 if self.recovery else 1.0)
        if why is None and self.heartbeat and moving and now - self.last_beat > HEARTBEAT_TIMEOUT:
            why = f'no heartbeat from executor for {now - self.last_beat:.2f} s'
        if why:
            self.stopped = why
            self.send_hold(q)
            self.event = {'why': why, 'predict': self.predict, 't_detect': now, 't_hold': now,
                          'min_z': min(p[2] for p in link_points(q)), 'travel': 0.0,
                          'q0': q, 'tool0': tool, 'stopped_after': None}
            self.get_logger().warning(f'SAFETY STOP: {why}')

    def send_hold(self, q):
        """지금 위치를 0.05초 뒤 목표로 보내 제어기가 그 자리에 서게 한다 (진행 중인 goal은 중단된다)."""
        traj = JointTrajectory(joint_names=JOINTS)
        traj.points = [JointTrajectoryPoint(positions=q, velocities=[0.0] * 6,
                                            time_from_start=Duration(nanosec=50_000_000))]
        self.hold.publish(traj)

    def track(self, now, q, v, tool):
        e = self.event
        e['min_z'] = min(e['min_z'], min(p[2] for p in link_points(q)))
        e['travel'] = max(e['travel'], math.dist(tool, e['tool0']))
        if e['stopped_after'] is None and max(abs(x) for x in v) < 0.01:
            e['stopped_after'] = now - e['t_detect']
            if self.log_path:
                with open(self.log_path, 'a', encoding='utf-8') as f:
                    f.write(json.dumps({k: e[k] for k in ('why', 'predict', 'min_z', 'travel',
                                                          'stopped_after')}) + '\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--predict', type=float, default=0.2, help='몇 초 앞 위치로 판단할지')
    ap.add_argument('--no-heartbeat', action='store_true', help='실행기 신호 감시 끄기')
    ap.add_argument('--log', default='', help='정지 기록 JSONL')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = SafetyMonitor(args.predict, not args.no_heartbeat, args.log)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
