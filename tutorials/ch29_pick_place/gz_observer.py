#!/usr/bin/env python3
"""29-4: ROS를 거치지 않고 Gazebo에서 상자 위치를 직접 읽어 성공을 판정하는 독립 관찰자.

Gazebo가 내보내는 /world/<월드>/pose/info(모든 모델의 위치)를 gz CLI로 한 번 받아,
pick_box의 위치·기울기를 과제 명세의 목표와 비교한다. 로봇 코드도, ROS 토픽도 쓰지 않는다.

사용법: python3 gz_observer.py [--world pick_place] [--model pick_box] [--target 0.45 0.25]
판정:   목표와 수평 거리 1 cm 미만, 기울기 5° 미만, 바닥에 놓임(중심 높이 0.025 ± 0.005 m)
"""
import argparse
import json
import math
import re
import subprocess

BOX_HALF = 0.025


def read_pose(world, model, timeout=10):
    """명령 gz topic -e -n 1의 출력(Pose_V 텍스트)에서 model의 위치와 자세(쿼터니언)를 꺼낸다."""
    text = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', f'/world/{world}/pose/info'],
                          capture_output=True, text=True, timeout=timeout).stdout
    return parse_pose(text, model)


def parse_pose(text, model):
    for block in re.split(r'\npose \{', '\n' + text):
        if re.search(rf'name: "{re.escape(model)}"', block):
            def field(section, key):
                m = re.search(rf'{section} \{{[^}}]*?{key}: ([-0-9.e]+)', block)
                return float(m.group(1)) if m else 0.0
            pos = [field('position', k) for k in 'xyz']
            quat = [field('orientation', k) for k in 'xyzw']
            if not any(quat):
                quat[3] = 1.0
            return pos, quat
    return None, None


def judge(pos, quat, target):
    qx, qy = quat[0], quat[1]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (qx * qx + qy * qy)))))
    err_xy = math.dist(pos[:2], target)
    return {'xyz': [round(v, 4) for v in pos], 'err_xy_m': round(err_xy, 4),
            'tilt_deg': round(tilt, 2),
            'success': err_xy < 0.01 and tilt < 5 and abs(pos[2] - BOX_HALF) < 0.005}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='pick_place')
    ap.add_argument('--model', default='pick_box')
    ap.add_argument('--target', type=float, nargs=2, default=[0.45, 0.25])
    args = ap.parse_args()
    pos, quat = read_pose(args.world, args.model)
    if pos is None:
        print(json.dumps({'observed': False, 'success': False}))
        return
    print(json.dumps({'observed': True, **judge(pos, quat, args.target)}, ensure_ascii=False))


if __name__ == '__main__':
    main()
