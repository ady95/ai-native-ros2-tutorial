#!/usr/bin/env python3
"""44-3: P 주변의 여러 자세에서 물품 6종을 찍어 분류기 재생 평가용 사진 묶음을 만든다.

Nav2 없이 시뮬레이션만 떠 있으면 된다. 로봇을 Gazebo 서비스로 옮겨 가며 찍는다.
자세는 Nav2가 P에 도착했을 때 실제로 생기는 오차 범위(위치 ±10 cm, 방향 ±15도)에서 고른다.

사용법: python3 capture_views.py <출력 폴더>
결과: <출력 폴더>/<물품>_<번호>.png, index.json
"""
import json
import math
import os
import sys

import cv2
from cv_bridge import CvBridge
from gz.msgs10.boolean_pb2 import Boolean
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from evaluator import Evaluator, ITEM_XY, ITEMS  # noqa: E402
# Pose는 evaluator(Pose_V)보다 먼저 가져오면 gz 콜백이 Pose_V를 풀지 못한다(실측)
from gz.msgs10.pose_pb2 import Pose  # noqa: E402,I100

POSES = [(-2.0 + dx, -0.5 + dy, yaw)
         for dx in (0.0, -0.1) for dy in (-0.1, 0.0, 0.1) for yaw in (-15, 0, 15)]


def set_robot(gz, x, y, yaw_deg):
    req = Pose()
    req.name = 'waffle_pi'
    req.position.x, req.position.y, req.position.z = x, y, 0.0
    req.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    req.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    ok, rep = gz.request('/world/default/set_pose', req, Pose, Boolean, 5000)
    return ok and rep.data


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    ev = Evaluator()                        # 물품 놓기·치우기, 시뮬레이션 시각을 그대로 쓴다
    frames = []
    ev.create_subscription(Image, '/camera/image_raw',
                           lambda m: frames.append((ev.sim, m)), qos_profile_sensor_data)
    ev.spin_until(lambda: ev.sim > 0, 60)
    bridge, index = CvBridge(), []
    for key, (kind, uri, yaw) in ITEMS.items():
        ev.spawn('view_item', uri, yaw)
        ev.spin_until(lambda: False, 2.0)
        for i, (x, y, a) in enumerate(POSES):
            set_robot(ev.gz, x, y, a)
            t = ev.sim
            ev.spin_until(lambda: False, 1.0)   # 영상이 새 자세로 바뀔 시간
            frames.clear()
            ev.spin_until(lambda: frames and frames[-1][0] > t + 0.5, 10)
            if not frames:
                continue
            name = f'{key}_{i:02d}.png'
            cv2.imwrite(os.path.join(out, name), bridge.imgmsg_to_cv2(frames[-1][1], 'bgr8'))
            b = math.degrees(math.atan2(ITEM_XY[1] - y, ITEM_XY[0] - x)) - a
            index.append({'file': name, 'item': key, 'kind': kind, 'pose': [x, y, a], 'item_bearing_deg': round(b, 1)})
            print(name, kind, round(b, 1), flush=True)
        ev.remove('view_item')
        ev.spin_until(lambda: False, 1.0)
    set_robot(ev.gz, -2.0, -0.5, 0)
    json.dump(index, open(os.path.join(out, 'index.json'), 'w'), indent=1)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
