#!/usr/bin/env python3
"""YOLO 학습 데이터를 시뮬레이터에서 자동으로 만든다(사람이 라벨을 그리지 않는다).

상자 3개를 무작위로 놓고 천장 카메라로 찍은 뒤, Gazebo의 실제 위치로 상자 꼭짓점 8개를
영상에 투영해 경계 상자(YOLO 형식)를 만든다.
사전 실행: ros2 launch ./pp45.launch.py
사용법:   python3 make_yolo_data.py <출력 폴더> --count 300 --seed0 10000
결과:     <출력>/images/{train,val}/*.png, labels/{train,val}/*.txt, data.yaml
"""
import argparse
import math
import os

import cv2
import rclpy

from arm import BOX, COLORS, OBSERVE, Arm

CLASSES = [f'{c}_box' for c in COLORS]


def corners(x, y, yaw):
    h = BOX / 2
    for dx in (-h, h):
        for dy in (-h, h):
            for z in (0.0, BOX):
                yield (x + dx * math.cos(yaw) - dy * math.sin(yaw),
                       y + dx * math.sin(yaw) + dy * math.cos(yaw), z)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--count', type=int, default=300)
    ap.add_argument('--seed0', type=int, default=10000)
    ap.add_argument('--val-every', type=int, default=6, help='이 간격마다 한 장을 검증용으로')
    args = ap.parse_args()
    for d in ('images/train', 'images/val', 'labels/train', 'labels/val'):
        os.makedirs(os.path.join(args.out, d), exist_ok=True)
    rclpy.init()
    arm = Arm()
    arm.wait_ready()
    arm.move_joints(OBSERVE)
    for i in range(args.count):
        seed = args.seed0 + i
        _, ok = arm.place_boxes(seed)
        if not ok:
            continue
        img = arm.fresh_image()
        st = arm.box_states()      # 라벨은 의도한 배치가 아니라 Gazebo의 실제 위치로 만든다
        h, w = img.shape[:2]
        rows = []
        for ci, c in enumerate(COLORS):
            b = arm.boxes[f'box_{c}']
            x, y = st[f'box_{c}']['xy']
            yaw = 2 * math.atan2(b.orientation.z, b.orientation.w)
            uv = [arm.world_to_pixel(*p) for p in corners(x, y, yaw)]
            u0, u1 = min(p[0] for p in uv), max(p[0] for p in uv)
            v0, v1 = min(p[1] for p in uv), max(p[1] for p in uv)
            rows.append(f'{ci} {(u0 + u1) / 2 / w:.6f} {(v0 + v1) / 2 / h:.6f} '
                        f'{(u1 - u0) / w:.6f} {(v1 - v0) / h:.6f}')
        split = 'val' if i % args.val_every == 0 else 'train'
        cv2.imwrite(os.path.join(args.out, 'images', split, f'{seed}.png'), img)
        with open(os.path.join(args.out, 'labels', split, f'{seed}.txt'), 'w') as f:
            f.write('\n'.join(rows) + '\n')
        if i % 50 == 0:
            print(f'{i}/{args.count}', flush=True)
    with open(os.path.join(args.out, 'data.yaml'), 'w') as f:
        f.write(f'path: {os.path.abspath(args.out)}\ntrain: images/train\nval: images/val\n'
                f'names: {CLASSES}\n')
    arm.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
