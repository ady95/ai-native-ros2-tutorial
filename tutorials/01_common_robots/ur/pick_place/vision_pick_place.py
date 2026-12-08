#!/usr/bin/env python3
"""천장 카메라로 빨간 상자를 찾아 집어 옮기는 Pick-and-Place 점검.

1) 상자를 무작위 위치·방향으로 옮긴다(Gazebo set_pose 서비스, --seed로 재현 가능)
2) 로봇을 카메라 시야 밖 관찰 자세로 보낸다
3) 영상에서 빨간 영역을 찾고(HSV), 중심 픽셀을 카메라 광선으로 바꿔 높이 plane_z 평면과 만나는 점을 구한다
   - 카메라는 윗면과 함께 카메라 쪽 옆면도 보므로, 빨간 영역의 중심은 윗면 중심보다 상자 3차원 중심에 가깝다.
     윗면 높이(--plane top)로 계산하면 카메라 중심 쪽으로 거리의 약 2 %만큼 치우치고,
     상자 중심 높이(--plane center, 기본)로 계산하면 이 치우침이 사라진다.
4) 추정 위치로 Pick-and-Place를 하고, Gazebo의 실제 위치로 인식 오차와 배치 결과를 잰다

사전 실행: ros2 launch ./pick_place.launch.py vision:=true
사용법:   python3 vision_pick_place.py [--seed 3]
"""
import argparse
import json
import math
import os
import random
import subprocess
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

from pick_place_check import (BOX, PLACE_XY, PickPlace, pick_and_place, setup_scene,
                              wait_ready)

CAMERA_FRAME = 'overhead_camera_optical'
WORLD_FRAME = 'world'
# 관찰 자세: 준비 자세를 어깨 축으로 180° 돌려 팔을 카메라 시야(x 약 0.04~0.86 m) 밖으로 뺀다
OBSERVE = [math.pi, -1.571, 1.571, -1.571, -1.571, 0.0]
PICK_REGION = {'x': (0.35, 0.60), 'y': (-0.40, -0.10)}   # 무작위 배치 범위 (도달 가능 + 시야 안)
MIN_PIXELS = 200


class VisionPickPlace(PickPlace):
    def __init__(self):
        super().__init__()
        self.bridge = CvBridge()
        self.image, self.info = None, None
        self.create_subscription(Image, '/overhead_camera/image',
                                 lambda m: setattr(self, 'image', m), 2)
        self.create_subscription(CameraInfo, '/overhead_camera/camera_info',
                                 lambda m: setattr(self, 'info', m), 2)

    def fresh_image(self, timeout=10.0):
        """지금 시각 이후에 찍힌 영상을 기다린다(팔이 멈춘 뒤의 장면)."""
        now = self.get_clock().now().nanoseconds
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            im = self.image
            if im is not None and self.info is not None:
                stamp = im.header.stamp.sec * 10**9 + im.header.stamp.nanosec
                if stamp > now:
                    return self.bridge.imgmsg_to_cv2(im, 'bgr8')
        return None

    def set_box_pose(self, x, y, yaw):
        req = (f'name: "pick_box", position: {{x: {x}, y: {y}, z: {BOX / 2 + 0.001}}}, '
               f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        r = subprocess.run(['gz', 'service', '-s', '/world/pick_place/set_pose',
                            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                            '--timeout', '3000', '--req', req],
                           capture_output=True, text=True, timeout=10)
        self.settle(1.5)
        return 'data: true' in r.stdout

    def pixel_to_world(self, u, v, plane_z):
        """픽셀 (u, v)를 지나는 카메라 광선이 높이 plane_z 평면과 만나는 세계 좌표."""
        k = self.info.k
        ray = np.array([(u - k[2]) / k[0], (v - k[5]) / k[4], 1.0])
        tf = self.tf_buffer.lookup_transform(WORLD_FRAME, CAMERA_FRAME, rclpy.time.Time()).transform
        q = tf.rotation
        rot = np.array([
            [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]])
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        d = rot @ ray
        s = (plane_z - origin[2]) / d[2]
        p = origin + s * d
        return float(p[0]), float(p[1])


def detect_red(img):
    """빨간 영역 중 가장 큰 덩어리의 중심 픽셀, 회전 각(도), 픽셀 수. 못 찾으면 None."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 120, 60), (10, 255, 255)) | \
        cv2.inRange(hsv, (170, 120, 60), (180, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    c = max(contours, key=cv2.contourArea)
    m = cv2.moments(c)
    if m['m00'] < MIN_PIXELS:
        return None, mask
    (_, _), (_, _), angle = cv2.minAreaRect(c)
    return {'u': m['m10'] / m['m00'], 'v': m['m01'] / m['m00'],
            'angle_deg': angle, 'pixels': int(m['m00'])}, mask


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=None)
    ap.add_argument('--save-dir', default='results')
    ap.add_argument('--plane', choices=['center', 'top'], default='center',
                    help='광선과 만나는 평면 높이: 상자 중심(BOX/2) 또는 윗면(BOX)')
    args = ap.parse_args()
    seed = args.seed if args.seed is not None else random.randrange(10**6)
    rng = random.Random(seed)

    rclpy.init()
    n = VisionPickPlace()
    plane_z = BOX / 2 if args.plane == 'center' else BOX
    out = {'seed': seed, 'plane': args.plane}
    t0 = time.monotonic()
    wait_ready(n, out)

    # 1) 무작위 배치
    tx = round(rng.uniform(*PICK_REGION['x']), 3)
    ty = round(rng.uniform(*PICK_REGION['y']), 3)
    tyaw = round(rng.uniform(-math.pi, math.pi), 3)
    out['set_pose_ok'] = n.set_box_pose(tx, ty, tyaw)
    truth = n.box_state()
    out['box_truth'] = truth

    # 2) 관찰 자세
    code, attempts = n.move_joints(OBSERVE)
    out['observe'] = {'error_code': code, 'attempts': attempts}

    # 3) 인식
    w = time.monotonic()
    img = n.fresh_image()
    det, mask = detect_red(img) if img is not None else (None, None)
    out['detect_wall_s'] = round(time.monotonic() - w, 2)
    if det is None:
        out['detected'] = False
        out['success'] = False
    else:
        ex, ey = n.pixel_to_world(det['u'], det['v'], plane_z)
        err = math.dist((ex, ey), truth['xyz'][:2])
        out['detected'] = True
        out['detection'] = {'pixel': [round(det['u'], 1), round(det['v'], 1)],
                            'pixels': det['pixels'], 'angle_deg': round(det['angle_deg'], 1),
                            'estimate_xy': [round(ex, 4), round(ey, 4)],
                            'error_m': round(err, 4)}
        os.makedirs(args.save_dir, exist_ok=True)
        vis = img.copy()
        cv2.drawContours(vis, cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                               cv2.CHAIN_APPROX_SIMPLE)[0], -1, (0, 255, 0), 2)
        cv2.drawMarker(vis, (int(det['u']), int(det['v'])), (255, 255, 0), cv2.MARKER_CROSS, 20, 2)
        cv2.imwrite(os.path.join(args.save_dir, f'vision_seed{seed}_{args.plane}.png'), vis)

        # 4) 추정 위치로 집기 (상자 방향은 영상 각도를 쓴다. 흡착이라 집는 데는 영향 없음)
        setup_scene(n, out, (ex, ey), math.radians(det['angle_deg']))
        pick_and_place(n, out, (ex, ey), PLACE_XY)

    out['total_wall_s'] = round(time.monotonic() - t0, 1)
    print(json.dumps(out, indent=2, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
