#!/usr/bin/env python3
"""VLA 시연 데이터 녹화: 기준 동작(정답 위치로 MoveIt 집기)을 10 Hz로 기록한다.

한 에피소드 = 준비 자세에서 시작해 지시한 색의 상자를 집어 놓을 자리에 내려놓고 올라오기까지.
프레임마다 천장·손목 영상(각 256x256), 관절 6개 + 흡착 명령(state), 지시문을 저장한다.
행동(action)은 to_lerobot.py가 '다음 프레임의 관절값 + 그 순간의 흡착 명령'으로 만든다.

사전 실행: ./sim.sh start
사용법:   python3 record_demos.py <출력 폴더> --first 1000 --count 60
결과:     <출력>/ep_<번호>.npz (overhead, wrist, state, task, seed, success)
"""
import argparse
import json
import os
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image

from arm import COLORS, OBSERVE, Arm, judge
from pick_place_check import JOINTS, READY

SIZE = 256
TEXT = {'red': '빨간 상자를 놓을 자리로 옮겨 줘.', 'green': '초록 상자를 놓을 자리로 옮겨 줘.',
        'blue': '파란 상자를 놓을 자리로 옮겨 줘.'}


class Recorder(Arm):
    def __init__(self):
        super().__init__()
        self.wrist = None
        self.suction_cmd = 0.0
        self.frames, self.recording = [], False
        self.create_subscription(Image, '/wrist_camera/image',
                                 lambda m: setattr(self, 'wrist', m), 2)
        self.create_timer(0.1, self.sample)     # 시뮬레이션 시계 기준 10 Hz

    def suction(self, on, wait=1.0):
        self.suction_cmd = 1.0 if on else 0.0
        return super().suction(on, wait)

    def sample(self):
        if not self.recording or self.image is None or self.wrist is None:
            return
        if not all(j in self.joints for j in JOINTS):
            return
        top = cv2.resize(self.bridge.imgmsg_to_cv2(self.image, 'rgb8'), (SIZE, SIZE))
        wr = cv2.resize(self.bridge.imgmsg_to_cv2(self.wrist, 'rgb8'), (SIZE, SIZE))
        state = [self.joints[j] for j in JOINTS] + [self.suction_cmd]
        self.frames.append((top, wr, np.array(state, np.float32)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--first', type=int, default=1000)
    ap.add_argument('--count', type=int, default=60)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rclpy.init()
    rec = Recorder()
    rec.wait_ready()
    rec.add_cup()
    for i in range(args.count):
        seed, color = args.first + i, COLORS[i % 3]
        path = os.path.join(args.out, f'ep_{seed}.npz')
        if os.path.exists(path):
            continue
        rec.move_joints(OBSERVE)
        rec.place_boxes(seed)
        rec.move_joints(READY)
        before = rec.box_states()
        target = f'box_{color}'
        rec.frames, log = [], []
        rec.settle(0.5)
        rec.recording = True
        t0 = time.monotonic()
        held = rec.pick(*before[target]['xy'], log)
        if held:
            rec.place(log)          # 마지막 '준비 자세로 복귀'까지 기록된다
        rec.recording = False
        after = rec.box_states()
        v = judge(before, after, target)
        top, wr, st = (np.stack(x) for x in zip(*rec.frames))
        np.savez_compressed(path, overhead=top, wrist=wr, state=st, task=TEXT[color],
                            seed=seed, success=v['success'])
        print(json.dumps({'seed': seed, 'color': color, 'frames': len(st),
                          'success': v['success'], 'wall_s': round(time.monotonic() - t0, 1)},
                         ensure_ascii=False), flush=True)
    rec.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
