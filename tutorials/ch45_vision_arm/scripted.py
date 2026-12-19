#!/usr/bin/env python3
"""정답 위치로 집는 기준 동작(상한선). Gazebo가 알려 주는 상자 실제 위치로 집어 놓는다.

인식이 완벽할 때의 성공률·시간을 재는 기준이자, VLA 시연 데이터를 만드는 시연자로 쓴다.
사전 실행: ros2 launch ./pp45.launch.py
사용법:   python3 scripted.py --seeds 1 3 --color red
"""
import argparse
import json
import time

import rclpy

from arm import OBSERVE, Arm, judge


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, nargs=2, default=[1, 1], help='시작·끝 시드')
    ap.add_argument('--color', default='red')
    args = ap.parse_args()
    rclpy.init()
    arm = Arm()
    print(json.dumps({'ready_s': arm.wait_ready()}), flush=True)
    arm.add_cup()
    for seed in range(args.seeds[0], args.seeds[1] + 1):
        t0 = time.monotonic()
        arm.move_joints(OBSERVE)
        lay, ok = arm.place_boxes(seed)
        before = arm.box_states()
        target = f'box_{args.color}'
        log = []
        held = arm.pick(*before[target]['xy'], log)
        if held:
            arm.place(log)
        after = arm.box_states()
        res = {'seed': seed, 'target': target, 'held': held, 'set_pose_ok': ok,
               **judge(before, after, target), 'wall_s': round(time.monotonic() - t0, 1),
               'steps': log}
        print(json.dumps(res, ensure_ascii=False), flush=True)
    arm.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
