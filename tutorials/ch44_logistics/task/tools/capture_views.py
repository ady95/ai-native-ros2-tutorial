#!/usr/bin/env python3
"""개발용: P 주변 여러 자세에서 시험 물품 4종을 찍어 사진 묶음을 만든다(분류기 재생 평가용).

시뮬레이션만 떠 있으면 된다(tools/dev_stack.sh start). 임무 노드는 끄고 쓴다.
로봇을 순간 이동시키므로 AMCL 위치가 어긋난다. 끝나면 dev_stack.sh stop → start로 새로 띄운다.
로봇을 Gazebo 서비스로 옮겨 가며 찍는다. 자세: 위치 ±10 cm, 방향 ±15도(P 도착 오차 범위).

사용법: python3 tools/capture_views.py <출력 폴더>
결과: <출력 폴더>/<물품>_<번호>.png, index.json([{file, item, kind, pose, item_bearing_deg}])
"""
import json
import math
import os
import sys
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from place_item import gz, MODELS  # noqa: E402

KIND = {'suitcase': 'suitcase', 'backpack': 'backpack', 'teddy_bear': 'teddy_bear', 'box': 'other'}
ITEM_XY = (-1.3, -0.5)
POSES = [(-2.0 + dx, -0.5 + dy, yaw)
         for dx in (0.0, -0.1) for dy in (-0.1, 0.0, 0.1) for yaw in (-15, 0, 15)]


def set_robot(x, y, yaw_deg):
    qz, qw = math.sin(math.radians(yaw_deg) / 2), math.cos(math.radians(yaw_deg) / 2)
    gz('/world/default/set_pose', 'gz.msgs.Pose',
       f"name: 'waffle_pi' position {{x: {x} y: {y} z: 0}} orientation {{z: {qz} w: {qw}}}")


def main():
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('capture_views')
    frames = []
    node.create_subscription(Image, '/camera/image_raw',
                             lambda m: frames.append((time.monotonic(), m)), qos_profile_sensor_data)
    bridge, index = CvBridge(), []
    for item, (uri, yaw) in MODELS.items():
        gz('/world/default/remove', 'gz.msgs.Entity', "name: 'dev_item' type: MODEL")
        gz('/world/default/create', 'gz.msgs.EntityFactory',
           f"sdf: '<sdf version=\"1.6\"><include><name>dev_item</name><uri>{uri}</uri>"
           f"<pose>{ITEM_XY[0]} {ITEM_XY[1]} 0 0 0 {yaw}</pose></include></sdf>'")
        for i, (x, y, a) in enumerate(POSES):
            set_robot(x, y, a)
            t = time.monotonic()
            frames.clear()
            while not frames or frames[-1][0] < t + 1.5:   # 새 자세의 영상이 올 때까지
                rclpy.spin_once(node, timeout_sec=0.1)
                if time.monotonic() - t > 15:
                    break
            if not frames:
                continue
            name = f'{item}_{i:02d}.png'
            cv2.imwrite(os.path.join(out, name), bridge.imgmsg_to_cv2(frames[-1][1], 'bgr8'))
            b = math.degrees(math.atan2(ITEM_XY[1] - y, ITEM_XY[0] - x)) - a
            index.append({'file': name, 'item': item, 'kind': KIND[item], 'pose': [x, y, a],
                          'item_bearing_deg': round(b, 1)})
            print(name, KIND[item], round(b, 1), flush=True)
    gz('/world/default/remove', 'gz.msgs.Entity', "name: 'dev_item' type: MODEL")
    set_robot(-2.0, -0.5, 0)
    json.dump(index, open(os.path.join(out, 'index.json'), 'w'), indent=1)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
