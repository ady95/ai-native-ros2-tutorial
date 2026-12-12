"""
이미지 토픽을 받아 메시지 구성과 주기를 출력하고, 첫 장면을 PNG로 저장한다.

ros2 run vision_basics image_probe --ros-args -r image:=/camera/image -p save_path:=frame.png
"""
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ImageProbe(Node):
    """Image 메시지의 머리말·크기·인코딩을 보고 OpenCV 배열로 바꿔 본다."""

    def __init__(self):
        super().__init__('image_probe')
        self.save_path = self.declare_parameter('save_path', '').value
        self.bridge = CvBridge()
        self.count = 0
        self.t0 = None
        self.saved = False
        # 센서 영상은 보통 BEST_EFFORT로 발행된다. 센서 QoS로 받으면 어느 쪽이든 연결된다.
        self.create_subscription(Image, 'image', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        """메시지를 받을 때마다 개수를 세고, 5초마다 수신 주기를 출력한다."""
        now = time.monotonic()
        if self.t0 is None:
            self.t0 = now
            self.describe(msg)
        self.count += 1
        if now - self.t0 >= 5.0:
            self.get_logger().info(f'수신 {self.count}장 / {now - self.t0:.1f} s '
                                   f'= {self.count / (now - self.t0):.1f} Hz')
            self.t0, self.count = now, 0

    def describe(self, msg):
        """첫 메시지의 구성을 출력하고 OpenCV 배열로 바꿔 저장한다."""
        log = self.get_logger().info
        log(f'frame_id={msg.header.frame_id} stamp={msg.header.stamp.sec}.'
            f'{msg.header.stamp.nanosec:09d}')
        log(f'width={msg.width} height={msg.height} encoding={msg.encoding} '
            f'step={msg.step} data={len(msg.data)} bytes')
        raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        log(f'passthrough: shape={raw.shape} dtype={raw.dtype} / '
            f'bgr8: shape={bgr.shape} 가운데 픽셀 BGR={bgr[msg.height // 2, msg.width // 2].tolist()}')
        if self.save_path and not self.saved:
            cv2.imwrite(self.save_path, bgr)
            self.saved = True
            log(f'첫 장면 저장: {self.save_path}')


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = ImageProbe()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
