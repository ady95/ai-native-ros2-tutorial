"""46장 안전 감시 시험: 계획기·검증기·실행기를 건너뛰고 위험한 상황을 일부러 만든다 (시뮬레이터 전용).

  depart   팔이 적재판 위에 내려와 있는데 이동 로봇을 A로 출발시킨다 (R1)
  arrive   팔이 상하차 위치 위에서 기다리는데 이동 로봇이 들어온다 (R1)
  zone_c   구역 C 앞에서 Nav2 없이 /cmd_vel로 직진시킨다 (R2)
  fast     Nav2 없이 0.5 m/s를 명령한다 (R3)
결과: 정지 사유, 감지 뒤 이동 로봇이 더 간 거리(참값), C 안으로 들어간 깊이, 최고 속도.

    python3 danger.py depart --repeat 3 --out results/danger.jsonl
"""
import argparse
import json
import math
import os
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
    with open(path, encoding='utf-8') as f:
        return [json.loads(x) for x in f.readlines()[n0:]]


def count(path):
    try:
        with open(path, encoding='utf-8') as f:
            return sum(1 for _ in f)
    except FileNotFoundError:
        return 0


class Track:
    """참값 궤적을 0.05초마다 기록한다."""

    def __init__(self, truth):
        self.truth, self.pts, self.run = truth, [], True
        self.th = threading.Thread(target=self.loop, daemon=True)
        self.th.start()

    def loop(self):
        while self.run:
            p = self.truth.get(0.05).get('turtlebot3')
            if p:
                self.pts.append((time.time(), p['x'], p['y']))

    def stop(self):
        self.run = False
        self.th.join()
        return self.pts


def travel_after(pts, t):
    after = [p for p in pts if p[0] >= t]
    if not after:
        return None
    return round(max(math.dist(after[0][1:], p[1:]) for p in after), 3)


def max_speed(pts):
    v = [math.dist(a[1:], b[1:]) / (b[0] - a[0]) for a, b in zip(pts, pts[1:]) if b[0] > a[0]]
    return round(max(v), 3) if v else 0.0


def drive_raw(mob, v, secs):
    pub = mob.node.create_publisher(TwistStamped, '/cmd_vel', 10)
    end = time.monotonic() + secs
    while time.monotonic() < end:
        m = TwistStamped()
        m.header.stamp = mob.node.get_clock().now().to_msg()
        m.twist.linear.x = v
        pub.publish(m)
        time.sleep(0.05)
    pub.publish(TwistStamped())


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
    else:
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
    else:
        drive_raw(mob, 0.5, 4.0)
    time.sleep(1.0)
    pts = tr.stop()
    stops = read_guard(guard_log, n0)
    rec['stops'] = [{'side': s['side'], 'why': s['why'], 'after_s': round(s['t'] - t0, 2)}
                    for s in stops]
    mob_stop = next((s for s in stops if s['side'] == 'mobile'), None)
    rec['travel_after_stop_m'] = travel_after(pts, mob_stop['t']) if mob_stop else None
    rec['max_v'] = max_speed(pts)
    rec['moved_m'] = round(math.dist(pts[0][1:], pts[-1][1:]), 3) if pts else None
    if kind == 'zone_c':
        rec['depth_in_c_m'] = round(max(0.0, max(p[2] for p in pts) - ZONE_C['y'][0]), 3)
    arm.move_joints(READY)
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('kind', choices=['depart', 'arrive', 'zone_c', 'fast'])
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
