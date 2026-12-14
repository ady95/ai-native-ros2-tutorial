#!/usr/bin/env python3
"""rosbag의 영상을 메모리에 올려 두고 정해진 주기로 다시 내보낸다 (32-3).

`ros2 bag play -r`로 배속을 올리면 재생기 자체가 큰 영상을 따라가지 못해 입력 주기가 흔들린다.
이 재생기는 영상을 미리 읽어 두고, 내보낼 때 header.stamp를 현재 시각으로 바꾼다.
검출 결과의 stamp(입력 영상의 stamp를 그대로 복사)와 수신 시각의 차이가 곧 처리 지연이 된다.
"""
import argparse
import sqlite3

import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image


def load(db3, topic, cls):
    con = sqlite3.connect(db3)
    rows = con.execute(
        'SELECT m.data FROM messages m JOIN topics t ON m.topic_id = t.id '
        'WHERE t.name = ? ORDER BY m.timestamp', (topic,)).fetchall()
    return [deserialize_message(r[0], cls) for r in rows]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db3')
    ap.add_argument('--rate', type=float, default=30.0)
    ap.add_argument('--image', default='/image_rect')
    ap.add_argument('--info', nargs='+', default=['/camera_info', '/camera_info_rect'])
    a = ap.parse_args()

    images = load(a.db3, '/image', Image)
    info = load(a.db3, '/camera_info', CameraInfo)[0]
    rclpy.init()
    node = rclpy.create_node('tag_replay')
    pub_img = node.create_publisher(Image, a.image, 10)
    pub_info = [node.create_publisher(CameraInfo, t, 10) for t in a.info]
    i = [0]

    def tick():
        img = images[i[0] % len(images)]
        img.header.stamp = node.get_clock().now().to_msg()
        info.header = img.header
        for p in pub_info:
            p.publish(info)
        pub_img.publish(img)
        i[0] += 1

    node.create_timer(1.0 / a.rate, tick)
    node.get_logger().info(f'{len(images)}장, {a.rate} Hz로 재생')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
