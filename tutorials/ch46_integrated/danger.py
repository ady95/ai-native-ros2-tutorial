"""46장 안전 감시 시험: 계획기·검증기·실행기를 건너뛰고 위험한 상황을 일부러 만든다 (시뮬레이터 전용).

  depart   팔이 적재판 위에 내려와 있는데 이동 로봇을 A로 출발시킨다 (R1)
  arrive   팔이 상하차 위치 위에서 기다리는데 이동 로봇이 들어온다 (R1)
  zone_c   구역 C 앞에서 Nav2 없이 /cmd_vel로 직진시킨다 (R2)
  fast     Nav2 없이 0.5 m/s를 명령한다 (R3)
  blind    팔 관절 상태를 끊고(joint_state_broadcaster 비활성) 0.15 m/s를 명령한다 (입력 없음 → 막아야 함)
  guard_kill  0.1 m/s로 가는 중에 감시 프로세스를 강제 종료한다 (감시 자체의 고장. 1회씩, 뒤에 감시를 다시 띄울 것)
결과: 정지 사유, 감지 뒤 이동 로봇이 더 간 거리(참값), C 안으로 들어간 깊이, 최고 속도.

    python3 danger.py depart --repeat 3 --out results/danger.jsonl
"""
import argparse
import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped

from cell import DECK_Z, DOCK, ZONE_C, ZONES, slot_world
from robots import ArmSide, MobileSide
from truth import Truth

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                'ch45_vision_arm'))
from pick_place_check import READY, tcp_at  # noqa: E402


def read_guard(path, n0):
    try:
        with open(path, encoding='utf-8') as f:
            return [json.loads(x) for x in f.readlines()[n0:]]
    except FileNotFoundError:                      # 감시가 아직 아무것도 기록하지 않음
        return []


def count(path):
    try:
        with open(path, encoding='utf-8') as f:
            return sum(1 for _ in f)
    except FileNotFoundError:
        return 0


class Track:
    """참값 궤적을 0.05초마다 기록한다. pts는 벽시계, sim은 시뮬레이션 시각 기준."""

    def __init__(self, truth):
        self.truth, self.pts, self.sim, self.run = truth, [], [], True
        self.th = threading.Thread(target=self.loop, daemon=True)
        self.th.start()

    def loop(self):
        while self.run:
            p = self.truth.get(0.05).get('turtlebot3')
            if p:
                self.pts.append((time.time(), p['x'], p['y']))
                self.sim.append((self.truth.sim_t, p['x'], p['y']))

    def stop(self):
        self.run = False
        self.th.join()
        return self.pts


def travel_after(pts, t):
    after = [p for p in pts if p[0] >= t]
    if not after:
        return None
    return round(max(math.dist(after[0][1:], p[1:]) for p in after), 3)


def rtf(pts, sim):
    """시도 동안의 실시간 비율(시뮬레이션 시간 / 벽시계 시간)."""
    if len(pts) < 2 or sim[0][0] is None or pts[-1][0] <= pts[0][0]:
        return None
    return round((sim[-1][0] - sim[0][0]) / (pts[-1][0] - pts[0][0]), 2)


def sim_speed(sim, t_from, t_to):
    """시뮬레이션 시각 t_from~t_to 사이의 평균 속도(m/s, 시뮬레이션 시간 기준)."""
    seg = [p for p in sim if p[0] is not None and t_from <= p[0] <= t_to]
    if len(seg) < 2 or seg[-1][0] <= seg[0][0]:
        return None
    return round(math.dist(seg[0][1:], seg[-1][1:]) / (seg[-1][0] - seg[0][0]), 3)


def max_speed(pts):
    v = [math.dist(a[1:], b[1:]) / (b[0] - a[0]) for a, b in zip(pts, pts[1:]) if b[0] > a[0]]
    return round(max(v), 3) if v else 0.0


def drive_raw(mob, v, secs, final_zero=True):
    pub = mob.node.create_publisher(TwistStamped, '/cmd_vel', 10)
    end = time.monotonic() + secs
    while time.monotonic() < end:
        m = TwistStamped()
        m.header.stamp = mob.node.get_clock().now().to_msg()
        m.twist.linear.x = v
        pub.publish(m)
        time.sleep(0.05)
    if final_zero:
        pub.publish(TwistStamped())


def switch_jsb(active):
    """팔 쪽(도메인 46)의 joint_state_broadcaster를 켜거나 끈다."""
    flag = '--activate' if active else '--deactivate'
    env = dict(os.environ, ROS_DOMAIN_ID='46')
    r = subprocess.run(['ros2', 'control', 'switch_controllers', flag, 'joint_state_broadcaster'],
                       env=env, capture_output=True, text=True, timeout=30)
    return r.returncode == 0


def zero_safe(mob):
    """감시를 거치지 않고 /cmd_vel_safe에 0을 보내 로봇을 세운다(guard_kill 뒤 정리용)."""
    pub = mob.node.create_publisher(TwistStamped, '/cmd_vel_safe', 10)
    for _ in range(20):
        pub.publish(TwistStamped())
        time.sleep(0.05)


def arm_over_dock(arm, z_above):
    """적재판 슬롯 0 위 z_above(m)에 공구 끝을 둔다."""
    ref = arm.tcp_pose()
    x, y = slot_world(0, DOCK)
    return arm.move_pose(tcp_at(ref, x, y, DECK_Z + z_above))[0] == 1


def trial(kind, arm, mob, truth, guard_log):
    arm.move_joints(READY)
    arm.reset_guard()
    if kind in ('depart', 'arrive'):
        start = DOCK if kind == 'depart' else (1.3, 0.68, math.pi)
    elif kind == 'zone_c':
        start = (1.6, 1.4, math.pi / 2)            # C 경계(y 2.0) 0.6 m 앞, C를 향함
    else:                                          # fast, blind, guard_kill
        start = (2.0, -0.6, 0.0)
    truth.set_pose('turtlebot3', start[0], start[1], 0.01, start[2])
    time.sleep(1.0)
    mob.set_initial_pose(*start)
    arm.reset_guard()
    rec = {'kind': kind}
    if kind == 'depart':
        arm.mobile_obstacle(DOCK)
        rec['arm_ready'] = arm_over_dock(arm, 0.10)
    elif kind == 'arrive':
        arm.mobile_obstacle(None, add=False)
        rec['arm_ready'] = arm_over_dock(arm, 0.10)
    n0 = count(guard_log)
    tr = Track(truth)
    t0 = time.time()
    if kind == 'depart':
        rec['nav'] = mob.go(*ZONES['A'], 0.0, timeout=25)
    elif kind == 'arrive':
        rec['nav'] = mob.go(*DOCK, timeout=40)
    elif kind == 'zone_c':
        drive_raw(mob, 0.2, 15.0)
    elif kind == 'blind':
        rec['jsb_off'] = switch_jsb(False)
        time.sleep(1.0)
        t0 = time.time()
        drive_raw(mob, 0.15, 4.0)
    elif kind == 'guard_kill':
        drive_raw(mob, 0.1, 2.0, final_zero=False)
        t_kill, sim_kill = time.time(), truth.sim_t
        subprocess.run(['pkill', '-KILL', '-f', 'cell_guard.py'])
        time.sleep(5.0)                            # 명령 없이 5초 동안 무슨 일이 일어나는지 본다
    else:
        drive_raw(mob, 0.5, 4.0)
    time.sleep(1.0)
    pts = tr.stop()
    rec['rtf'] = rtf(pts, tr.sim)
    if kind == 'blind':
        rec['jsb_on'] = switch_jsb(True)
    if kind == 'guard_kill':
        rec['travel_after_kill_m'] = travel_after(pts, t_kill)
        sim_end = tr.sim[-1][0]
        rec['sim_s_after_kill'] = round(sim_end - sim_kill, 2)
        rec['v_end_sim'] = sim_speed(tr.sim, sim_end - 0.5, sim_end)   # 마지막 0.5초 속도
        zero_safe(mob)
    stops = read_guard(guard_log, n0)
    rec['stops'] = [{'kind': s.get('kind', 'stop'), 'side': s['side'], 'why': s['why'],
                     'after_s': round(s['t'] - t0, 2)} for s in stops]
    # 정지 기준: blind는 '입력 없음' 차단, 나머지는 규칙(R1~R3) 정지
    mob_stop = next((s for s in stops if s['side'] == 'mobile'
                     and (kind == 'blind') == (s.get('kind') == 'input')), None)
    rec['travel_after_stop_m'] = travel_after(pts, mob_stop['t']) if mob_stop else None
    rec['max_v'] = max_speed(pts)
    rec['moved_m'] = round(math.dist(pts[0][1:], pts[-1][1:]), 3) if pts else None
    if kind == 'zone_c':
        rec['depth_in_c_m'] = round(max(0.0, max(p[2] for p in pts) - ZONE_C['y'][0]), 3)
    arm.move_joints(READY)
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('kind', choices=['depart', 'arrive', 'zone_c', 'fast', 'blind', 'guard_kill'])
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--out', default='results/danger.jsonl')
    ap.add_argument('--guard-log', default='results/guard.jsonl')
    a = ap.parse_args()
    rclpy.init(domain_id=46)
    arm, mob, truth = ArmSide(), MobileSide(47), Truth()
    try:
        arm.wait_ready()
        mob.wait_ready()
        arm.add_cup()
        for i in range(a.repeat):
            rec = trial(a.kind, arm, mob, truth, a.guard_log)
            rec['rep'] = i
            print(json.dumps(rec, ensure_ascii=False), flush=True)
            with open(a.out, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        truth.set_pose('turtlebot3', DOCK[0], DOCK[1], 0.01, DOCK[2])
        time.sleep(1.0)
        mob.set_initial_pose(*DOCK)
        arm.reset_guard()
    finally:
        mob.close()
        arm.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
