#!/usr/bin/env python3
"""PoC 2의 VLA 방식: 미세 조정한 SmolVLA가 관절 명령과 흡착을 직접 낸다.

poc2.py와 같은 과제·배치·판정을 쓴다. 정책은 vla/policy_server.py가 HTTP로 서비스한다.
루프: 관측(천장·손목 영상, 관절 6 + 흡착) → 행동 묶음 50단계 → 앞 STEPS단계만 관절 궤적으로 실행
      (흡착 값이 바뀌는 곳에서 궤적을 끊고 흡착을 켜거나 끈다) → 다시 관측
사전 실행: ./sim.sh start, (GPU 쪽) python vla/policy_server.py <모델> --port 8045
사용법: python3 vla_eval.py --out results/vla.jsonl [--steps 10] [--max-s 40]
"""
import argparse
import base64
import json
import math
import time
import urllib.request

import cv2
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint

from arm import OBSERVE, judge
from pick_place_check import JOINTS, READY
from poc2 import tasks
from record_demos import SIZE, Recorder

MAX_SPEED = 1.0       # rad/s. 한 단계의 관절 변화가 크면 시간을 늘려 이 속도를 넘지 않게 한다


def b64png(img_rgb):
    return base64.b64encode(cv2.imencode('.png', cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR))[1]
                            .tobytes()).decode()


class VLARunner(Recorder):
    def __init__(self, url):
        super().__init__()
        self.url = url
        self.traj = ActionClient(self, FollowJointTrajectory,
                                 '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        self.infer = []

    def observe(self):
        top = cv2.resize(self.bridge.imgmsg_to_cv2(self.image, 'rgb8'), (SIZE, SIZE))
        wr = cv2.resize(self.bridge.imgmsg_to_cv2(self.wrist, 'rgb8'), (SIZE, SIZE))
        return top, wr, [self.joints[j] for j in JOINTS] + [self.suction_cmd]

    def act(self, task):
        top, wr, state = self.observe()
        body = json.dumps({'camera1': b64png(top), 'camera2': b64png(wr), 'state': state,
                           'task': task}).encode()
        req = urllib.request.Request(self.url, body, {'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=30) as r:
            out = json.load(r)
        self.infer.append(out['infer_s'])
        return out['actions']

    def run_joints(self, points):
        """관절 목표 목록을 한 궤적으로 실행하고 끝날 때까지 기다린다."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        t, prev = 0.0, [self.joints[j] for j in JOINTS]
        for p in points:
            t += max(0.1, max(abs(a - b) for a, b in zip(p, prev)) / MAX_SPEED)
            pt = JointTrajectoryPoint(positions=[float(v) for v in p])
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(pt)
            prev = p
        h = self.wait(self.traj.send_goal_async(goal))
        if h is None or not h.accepted:
            return False
        self.wait(h.get_result_async(), timeout=t + 10)
        return True


def tip_report(r, target):
    """흡착을 켠 순간의 컵 끝 위치와 정답 상자 윗면 중심까지의 거리(실패 원인 분석용)."""
    p = r.tcp_pose().position
    tip = (p.x, p.y, p.z - 0.05)            # 공구가 아래를 향하므로 컵 끝은 tool0 5 cm 아래
    out = {'tip': [round(v, 3) for v in tip], 'held': r.holding}
    if target:
        b = r.boxes[target].position
        out['dxy_mm'] = round(math.hypot(tip[0] - b.x, tip[1] - b.y) * 1000, 1)
        out['dz_mm'] = round((tip[2] - (b.z + 0.025)) * 1000, 1)
    return out


def episode(r, task, steps, max_s):
    """반환: 실행 기록. 흡착을 한 번 켰다 끈 뒤 준비 자세 근처로 돌아오면 일찍 끝낸다."""
    t0, chunks, grabbed, released = time.monotonic(), 0, False, False
    events = []
    while time.monotonic() - t0 < max_s:
        acts = r.act(task['text'])[:steps]
        chunks += 1
        seg = []
        for a in acts:
            want = 1.0 if a[6] > 0.5 else 0.0
            if want != r.suction_cmd:
                if seg:
                    r.run_joints(seg)
                    seg = []
                r.suction(want == 1.0, wait=0.3)
                if want == 1.0:
                    events.append(tip_report(r, task['target']))
                grabbed |= want == 1.0
                released |= grabbed and want == 0.0
            seg.append(a[:6])
        if seg:
            r.run_joints(seg)
        home = max(abs(r.joints[j] - v) for j, v in zip(JOINTS, READY))
        if released and home < 0.1:
            break
    if r.suction_cmd:
        r.suction(False)
    return {'chunks': chunks, 'grabbed': grabbed, 'released': released, 'suction_on': events,
            'policy_s': round(time.monotonic() - t0, 1)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--url', default='http://127.0.0.1:8045/act')
    ap.add_argument('--steps', type=int, default=10, help='행동 묶음에서 실행할 단계 수')
    ap.add_argument('--max-s', type=float, default=40.0)
    ap.add_argument('--first', type=int, default=101)
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--only', nargs='*', default=None)
    args = ap.parse_args()
    rclpy.init()
    r = VLARunner(args.url)
    r.wait_ready()
    r.add_cup()
    r.traj.wait_for_server(timeout_sec=30)
    with open(args.out, 'a') as f:
        for task in tasks(args.first, args.rounds):
            if args.only and task['rule'] not in args.only:
                continue
            t0 = time.monotonic()
            r.move_joints(OBSERVE)
            _, ok = r.place_boxes(task['seed'])
            before = r.box_states()
            r.move_joints(READY)
            r.settle(0.5)
            r.infer = []
            res = episode(r, task, args.steps, args.max_s)
            r.move_joints(OBSERVE)
            after = r.box_states()
            verdict = judge(before, after, task['target'], reported_none=not res['grabbed'])
            row = {'method': 'vla', **task, 'set_pose_ok': ok, **verdict, **res,
                   'infer_median_s': sorted(r.infer)[len(r.infer) // 2] if r.infer else None,
                   'wall_s': round(time.monotonic() - t0, 1)}
            f.write(json.dumps(row, ensure_ascii=False) + '\n')
            f.flush()
            print(task['seed'], task['rule'], verdict['success'], res, flush=True)
    r.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
