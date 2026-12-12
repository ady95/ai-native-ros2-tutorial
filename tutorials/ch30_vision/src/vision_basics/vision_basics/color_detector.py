"""
색 분할 인식 노드: 영상에서 지정한 색 덩어리를 찾아 Detection2DArray로 발행한다.

ros2 run vision_basics color_detector --ros-args -r image:=/camera/image \
    -p labels:="['red','green']"
"""
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_basics.color import DEFAULT_HSV, detect_color
from vision_basics.detections import make_array, make_detection
from vision_msgs.msg import Detection2DArray


class ColorDetector(Node):
    """labels에 적은 색마다 가장 큰 덩어리 max_per_label개를 인식 결과로 낸다."""

    def __init__(self):
        super().__init__('color_detector')
        self.labels = self.declare_parameter('labels', ['red']).value
        self.ranges = {}
        for label in self.labels:
            default = DEFAULT_HSV.get(label, [0, 0, 0, 179, 255, 255])
            self.ranges[label] = list(self.declare_parameter(f'hsv.{label}', default).value)
        self.min_area = self.declare_parameter('min_area', 100).value
        self.max_per_label = self.declare_parameter('max_per_label', 1).value
        self.publish_debug = self.declare_parameter('publish_debug_image', False).value

        self.bridge = CvBridge()
        self.pub = self.create_publisher(Detection2DArray, 'detections', 10)
        self.debug_pub = self.create_publisher(Image, 'detections/image', 2)
        self.create_subscription(Image, 'image', self.on_image, qos_profile_sensor_data)
        self.times = []
        self.get_logger().info(f'색 범위: {self.ranges}')

    def on_image(self, msg):
        """영상 한 장을 처리해 인식 결과를 발행한다(헤더는 원본 영상 것을 그대로 쓴다)."""
        t = time.perf_counter()
        # rgb8로 들어온 영상도 bgr8로 바꿔야 OpenCV의 색 순서와 맞는다(30-1)
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        dets = []
        for label, hsv_range in self.ranges.items():
            for b in detect_color(bgr, hsv_range, self.min_area)[:self.max_per_label]:
                dets.append(make_detection(msg.header, label, 1.0,
                                           b['cx'], b['cy'], b['w'], b['h']))
                if self.publish_debug:
                    cv2.rectangle(bgr, (b['x'], b['y']), (b['x'] + b['w'], b['y'] + b['h']),
                                  (255, 255, 255), 2)
        self.pub.publish(make_array(msg.header, dets))
        if self.publish_debug:
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(bgr, 'bgr8', msg.header))
        self.times.append(time.perf_counter() - t)
        if len(self.times) == 50:
            ms = sorted(self.times)
            self.get_logger().info(f'처리 시간 중앙값 {ms[25] * 1000:.1f} ms, 최대 {ms[-1] * 1000:.1f} ms '
                                   f'(최근 인식 {len(dets)}개)')
            self.times = []


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
