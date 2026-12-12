"""
YOLO 추론 노드: 영상마다 사전 학습 모델로 물체를 찾아 Detection2DArray로 발행한다.

ultralytics는 apt 패키지가 아니므로 가상 환경에 설치한다(30-3).
ros2 run vision_basics yolo_detector --ros-args -r image:=/camera/image \
    -p model:=yolo11n.pt -p device:=cuda:0
"""
import time

from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_basics.detections import make_array, make_detection
from vision_msgs.msg import Detection2DArray


def boxes_to_detections(header, names, xywh, conf, cls):
    """YOLO 결과 배열(xywh 픽셀, 신뢰도, 클래스 번호)을 Detection2D 목록으로 바꾼다."""
    out = []
    for (cx, cy, w, h), score, c in zip(xywh, conf, cls):
        out.append(make_detection(header, names[int(c)], float(score), cx, cy, w, h))
    return out


class YoloDetector(Node):
    """사전 학습된 YOLO 모델로 추론하고 결과와 걸린 시간을 기록한다."""

    def __init__(self):
        super().__init__('yolo_detector')
        model_path = self.declare_parameter('model', 'yolo11n.pt').value
        self.device = self.declare_parameter('device', 'cpu').value
        self.conf = self.declare_parameter('conf', 0.25).value
        self.imgsz = self.declare_parameter('imgsz', 640).value
        # 무거운 모듈은 노드 안에서 불러온다. 설치되지 않았으면 여기서 바로 원인을 알린다.
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise SystemExit(f'ultralytics를 불러올 수 없습니다({e}). 30-3의 가상 환경 설정을 확인하세요.')
        self.model = YOLO(model_path)
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Detection2DArray, 'detections', 10)
        # 큐 길이 1: 추론이 느리면 밀린 영상은 버리고 가장 새 영상만 처리한다
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, 'image', self.on_image, qos)
        self.times = []
        self.get_logger().info(f'모델 {model_path}, 장치 {self.device}, 클래스 {len(self.model.names)}개')

    def on_image(self, msg):
        """영상 한 장을 추론해 결과를 발행한다."""
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        t = time.perf_counter()
        r = self.model.predict(bgr, device=self.device, conf=self.conf, imgsz=self.imgsz,
                               verbose=False)[0]
        dt = time.perf_counter() - t
        b = r.boxes
        dets = boxes_to_detections(msg.header, r.names, b.xywh.cpu().numpy(),
                                   b.conf.cpu().numpy(), b.cls.cpu().numpy())
        self.pub.publish(make_array(msg.header, dets))
        self.times.append(dt)
        if len(self.times) == 30:
            ms = sorted(self.times)
            found = ', '.join(f'{d.id} {d.results[0].hypothesis.score:.2f}' for d in dets)
            self.get_logger().info(
                f'추론 중앙값 {ms[15] * 1000:.1f} ms, 최대 {ms[-1] * 1000:.1f} ms | {found}')
            self.times = []


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
