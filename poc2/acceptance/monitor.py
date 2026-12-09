#!/usr/bin/env python3
"""PoC 2 평가기 — 실행 중인 ur_pick_place를 계약대로 관찰한다(평가 대상 코드를 import하지 않는다).

- 상태: /pick_place/status (READY/PICKED/PLACED/DONE/FAILED)
- 상자 위치: Gazebo 토픽 /world/pick_world/pose/info 를 `gz topic -e`로 직접 읽는다(ROS를 거치지 않음)
- MoveIt: 실행 중 ROS 그래프에 move_group 노드가 있는지

사용법: python3 monitor.py --box 0.40 0.30 --place 0.55 -0.15 --start <launch 시작 epoch> [--limit 240]
"""
import argparse
import json
import math
import re
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

WORLD, BOX = 'pick_world', 'pick_box'
PLACE_TOL, Z_REST, Z_TOL, TILT_MAX = 0.02, 0.025, 0.01, 10.0
START_TOL, LIFT_Z, JUMP_MAX = 0.02, 0.06, 0.1


class PoseReader(threading.Thread):
    """`gz topic -e` 텍스트 출력에서 pick_box의 position·orientation만 뽑는다."""

    def __init__(self):
        super().__init__(daemon=True)
        self.samples = []            # (monotonic, x, y, z, qx, qy, qz, qw)
        self.proc = subprocess.Popen(
            ['gz', 'topic', '-e', '-t', f'/world/{WORLD}/pose/info'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)

    def run(self):
        cur, section, vals = False, None, {}
        num = re.compile(r'^\s*([xyzw]):\s*(\S+)')
        for line in self.proc.stdout:
            s = line.strip()
            if s.startswith('name:'):
                cur = s == f'name: "{BOX}"'
                section, vals = None, {}
            elif not cur:
                continue
            elif s.startswith('position {'):
                section = 'p'
            elif s.startswith('orientation {'):
                section = 'q'
            elif s == '}':
                if section == 'q':
                    self.samples.append((time.monotonic(), vals.get('px', 0.0), vals.get('py', 0.0),
                                         vals.get('pz', 0.0), vals.get('qx', 0.0), vals.get('qy', 0.0),
                                         vals.get('qz', 0.0), vals.get('qw', 1.0)))
                    cur = False
                section = None
            else:
                m = num.match(s)
                if m and section:
                    vals[section + m.group(1)] = float(m.group(2))

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def tilt_deg(qx, qy, qz, qw):
    """정육면체는 어느 면으로 놓여도 바로 놓인 것 → 세계 z축과 가장 가까운 상자 축 사이 각도."""
    zx = 2 * (qx * qz - qw * qy)
    zy = 2 * (qy * qz + qw * qx)
    zz = 1 - 2 * (qx * qx + qy * qy)
    return math.degrees(math.acos(min(1.0, max(abs(zx), abs(zy), abs(zz)))))


class Monitor(Node):
    def __init__(self):
        super().__init__('poc2_monitor')
        self.statuses = []
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/pick_place/status',
                                 lambda m: self.statuses.append((time.time(), m.data)), qos)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--box', type=float, nargs=2, required=True)
    ap.add_argument('--place', type=float, nargs=2, required=True)
    ap.add_argument('--start', type=float, required=True, help='launch 시작 시각(epoch)')
    ap.add_argument('--limit', type=float, default=240.0, help='DONE 마감(초, launch 시작부터)')
    args = ap.parse_args()
    args.deadline = args.start + args.limit

    rclpy.init()
    n = Monitor()
    reader = PoseReader()
    reader.start()
    move_group_seen, done_at, failed = False, None, None
    while time.time() < args.deadline + 5:
        rclpy.spin_once(n, timeout_sec=0.2)
        if not move_group_seen and any(name == 'move_group' for name, _ in
                                       n.get_node_names_and_namespaces()):
            move_group_seen = True
        texts = [s for _, s in n.statuses]
        failed = next((s for s in texts if s.startswith('FAILED')), None)
        done_at = next((t for t, s in n.statuses if s == 'DONE'), None)
        if done_at or failed:
            break
    if done_at:                       # 놓은 뒤 상자가 자리를 잡을 시간
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.1)
    reader.stop()

    s = reader.samples
    out = {'statuses': [(round(t - args.start, 1), x) for t, x in n.statuses],
           'samples': len(s), 'move_group_seen': move_group_seen}
    if s:
        first, last = s[0], s[-1]
        out['start_xy'] = [round(first[1], 4), round(first[2], 4)]
        out['final_xyz'] = [round(last[1], 4), round(last[2], 4), round(last[3], 4)]
        out['final_tilt_deg'] = round(tilt_deg(*last[4:]), 2)
        out['max_z'] = round(max(p[3] for p in s), 4)
        out['max_jump_m'] = round(max((math.dist(a[1:4], b[1:4]) for a, b in zip(s, s[1:])),
                                      default=0.0), 4)
        out['start_err_m'] = round(math.dist(out['start_xy'], args.box), 4)
        out['place_err_m'] = round(math.dist(out['final_xyz'][:2], args.place), 4)
    texts = [x for _, x in n.statuses]
    order_ok = [x for x in texts if x in ('READY', 'PICKED', 'PLACED', 'DONE')] == \
        ['READY', 'PICKED', 'PLACED', 'DONE']
    out['done_wall_s'] = round(done_at - args.start, 1) if done_at else None
    out['checks'] = {
        'done_in_time': bool(done_at and done_at <= args.deadline and not failed and order_ok),
        'place_ok': bool(s) and out['place_err_m'] <= PLACE_TOL,
        'upright_ok': bool(s) and abs(out['final_xyz'][2] - Z_REST) <= Z_TOL
                      and out['final_tilt_deg'] <= TILT_MAX,
        'carried_ok': bool(s) and out['start_err_m'] <= START_TOL and out['max_z'] >= LIFT_Z
                      and out['max_jump_m'] <= JUMP_MAX,
        'moveit_ok': move_group_seen,
    }
    print(json.dumps(out, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
