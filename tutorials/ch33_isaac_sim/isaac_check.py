"""33장: ROS 2 쪽에서 Isaac Sim 토픽을 확인하고 UR5e를 움직여 본다.

    python3 isaac_check.py            # Isaac Sim (ur5e_bridge.py)
    python3 isaac_check.py --gazebo   # 비교용: Gazebo (forward_position_controller)

1) 10초 동안 /clock, /joint_states, /rgb 주기와 실시간 비율(RTF)을 잰다.
2) use_sim_time=True인 노드의 시계가 /clock을 따르는지 본다.
3) 현재 자세를 2초 명령해 명령 경로를 확인한 뒤, 3초짜리 보간 위치 명령으로
   시작 자세 -> HOME -> POSE_A -> HOME을 보낸다. 움직이는 동안의 추종 오차,
   끝난 뒤 0.01 rad 안에 드는 시간, 최종 오차를 잰다.
"""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray

UR_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
             'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
HOME = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]      # 19장과 같은 자세
POSE_A = [0.8, -1.2, 1.2, -1.6, -1.57, 0.5]
TOL = 0.01


def stamp_s(t):
    return t.sec + t.nanosec * 1e-9


class IsaacCheck(Node):
    def __init__(self, gazebo=False):
        super().__init__('isaac_check',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.n = {'clock': 0, 'joint_states': 0, 'rgb': 0}
        self.clock = None             # 마지막 /clock (sim 시각, 받은 wall 시각)
        self.joints = {}
        self.js_lag = []              # joint_states stamp - 직전 /clock
        self.rgb_info = None
        self.create_subscription(Clock, 'clock', self.on_clock, 10)
        self.create_subscription(JointState, 'joint_states', self.on_js, 10)
        self.create_subscription(Image, 'rgb', self.on_rgb, qos_profile_sensor_data)
        self.gazebo = gazebo
        if gazebo:   # ros2_control의 위치 제어기: 관절 순서대로 값만 담는다
            self.cmd = self.create_publisher(
                Float64MultiArray, 'forward_position_controller/commands', 10)
        else:        # Isaac Sim의 ROS2SubscribeJointState: 이름과 위치를 함께 담는다
            self.cmd = self.create_publisher(JointState, 'joint_command', 10)

    def on_clock(self, m):
        self.n['clock'] += 1
        self.clock = (stamp_s(m.clock), time.monotonic())

    def on_js(self, m):
        self.n['joint_states'] += 1
        self.joints = dict(zip(m.name, m.position))
        if self.clock:
            self.js_lag.append(stamp_s(m.header.stamp) - self.clock[0])

    def on_rgb(self, m):
        self.n['rgb'] += 1
        self.rgb_info = f'{m.width}x{m.height} {m.encoding}'

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def measure_rates(self, sec=10.0):
        self.spin_for(3.0)            # 연결이 자리 잡을 때까지
        if not self.clock:
            return {'error': '/clock을 받지 못함 (설정 확인: 33-2 문제 해결)'}
        before = dict(self.n)
        sim0 = self.clock[0]
        w0 = time.monotonic()
        self.spin_for(sec)
        dt = time.monotonic() - w0
        out = {k + '_hz': round((self.n[k] - before[k]) / dt, 1) for k in self.n}
        out['rtf'] = round((self.clock[0] - sim0) / dt, 3)
        out['rgb'] = self.rgb_info
        lag = sorted(self.js_lag[-200:])
        out['joint_stamp_minus_clock_ms'] = round(lag[len(lag) // 2] * 1000, 1) if lag else None
        sim_now = self.get_clock().now().nanoseconds * 1e-9
        out['node_now_minus_clock_s'] = round(sim_now - self.clock[0], 3)
        out['joint_names'] = sorted(self.joints)
        return out

    def send(self, q):
        if self.gazebo:
            self.cmd.publish(Float64MultiArray(data=list(q)))
        else:
            self.cmd.publish(JointState(name=UR_JOINTS, position=list(q)))

    def hold_current(self, sec=2.0):
        """현재 자세를 그대로 명령해 명령 경로가 이어졌는지 먼저 확인한다."""
        q = [self.joints[j] for j in UR_JOINTS]
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.send(q)
            self.spin_for(0.02)
        return round(math.degrees(self.max_err(q)), 3)

    def move(self, target, duration=3.0, hold=1.5):
        """궤적 제어기처럼 duration초(sim) 동안 50 Hz로 보간한 위치 명령을 보낸다."""
        start = [self.joints[j] for j in UR_JOINTS]
        s0 = self.clock[0]
        track, settled, last = 0.0, None, 0.0
        while True:
            t = self.clock[0] - s0
            a = min(t / duration, 1.0)
            a = 0.5 - 0.5 * math.cos(math.pi * a)          # 처음과 끝에서 천천히
            cmd = [q0 + (q1 - q0) * a for q0, q1 in zip(start, target)]
            if time.monotonic() - last >= 0.02:
                self.send(cmd)
                last = time.monotonic()
            rclpy.spin_once(self, timeout_sec=0.005)
            track = max(track, self.max_err(cmd))
            if t >= duration:
                if settled is None and self.max_err(target) < TOL:
                    settled = t - duration
                if t >= duration + hold:
                    break
        return {'start_deg': [round(math.degrees(q), 1) for q in start],
                'track_max_err_deg': round(math.degrees(track), 3),
                'settle_after_end_s': round(settled, 2) if settled is not None else None,
                'final_max_err_deg': round(math.degrees(self.max_err(target)), 3)}

    def max_err(self, target):
        if not all(j in self.joints for j in UR_JOINTS):
            return None
        return max(abs(self.joints[j] - q) for j, q in zip(UR_JOINTS, target))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--gazebo', action='store_true')
    a = ap.parse_args()
    rclpy.init()
    node = IsaacCheck(gazebo=a.gazebo)
    result = {'rates': node.measure_rates()}
    if 'error' not in result['rates']:
        result['hold_err_deg'] = node.hold_current()
        result['to_home'] = node.move(HOME)
        result['home_to_a'] = node.move(POSE_A)
        result['a_to_home'] = node.move(HOME)
    print(json.dumps(result, ensure_ascii=False, indent=1))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
