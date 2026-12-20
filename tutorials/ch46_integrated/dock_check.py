"""상하차 위치 정확도: 구역을 돌아 D로 돌아왔을 때 AMCL 추정과 Gazebo 참값의 차이를 잰다.

go_dock()의 제자리 갱신(nomotion update) 전후를 비교한다. 적재판에 놓을 자리는 추정값으로 계산하므로
이 차이가 곧 상자가 슬롯 중심에서 벗어나는 거리다.

    python3 dock_check.py --repeat 3 --out results/dock.jsonl
"""
import argparse
import json
import math
import time

import rclpy

from cell import DOCK, ZONES
from robots import MobileSide
from truth import Truth


def err(est, t):
    """추정 - 참값. fwd·side는 로봇 좌표계(앞, 왼쪽) 성분이다."""
    dx, dy = est[0] - t['x'], est[1] - t['y']
    c, s = math.cos(t['yaw']), math.sin(t['yaw'])
    return {'xy_m': round(math.hypot(dx, dy), 4), 'fwd_m': round(c * dx + s * dy, 4),
            'side_m': round(-s * dx + c * dy, 4),
            'yaw_rad': round(abs(math.remainder(est[2] - t['yaw'], math.tau)), 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--out', default='results/dock.jsonl')
    a = ap.parse_args()
    mob, truth = MobileSide(47), Truth()
    try:
        mob.wait_ready()
        for i in range(a.repeat):
            zone = 'AB'[i % 2]
            mob.go(*ZONES[zone], 0.0)
            ok, dt = mob.go(*DOCK)                    # 갱신 없이 도착
            time.sleep(0.5)
            before = err(mob.pose(), truth.get()['turtlebot3'])
            mob.go_dock(settle=5)                     # 이미 D에 있으므로 제자리 갱신만 한다
            after = err(mob.pose(), truth.get()['turtlebot3'])
            t = truth.get()['turtlebot3']
            rec = {'rep': i, 'from': zone, 'nav_ok': ok, 'nav_s': dt, 'before': before,
                   'after': after, 'truth_from_dock_m': round(math.dist((t['x'], t['y']),
                                                                        DOCK[:2]), 4)}
            print(json.dumps(rec), flush=True)
            with open(a.out, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec) + '\n')
    finally:
        mob.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
