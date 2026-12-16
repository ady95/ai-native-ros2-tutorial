"""
VLM 장면 이해 노드: 최신 카메라 영상에 질문을 붙여 VLM 서버에 보내고 답을 토픽으로 발행한다.

VLM 한 번 호출은 수백 ms~수 초가 걸리므로 영상마다 부르지 않는다.
question 토픽으로 질문이 오거나 period 초마다 한 번만 부르고, 호출은 별도 스레드에서 한다.

ros2 run vlm_scene vlm_node --ros-args -r image:=/camera/image \
    -p base_url:=http://localhost:11434/v1 -p model:=qwen3.5:4b -p reasoning_effort:=none
"""
import json
import os
import threading
import time

from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from vlm_scene.vlm_client import (
    ask, boxes_to_pixels, build_request, DETECT_PROMPT, encode_image, parse_json)


def make_detections(header, boxes):
    """(label, cx, cy, w, h) 목록을 원본 영상 header를 가진 Detection2DArray로 만든다."""
    msg = Detection2DArray()
    msg.header = header
    for label, cx, cy, w, h in boxes:
        d = Detection2D()
        d.header = header
        d.id = label
        d.bbox.center.position.x = float(cx)
        d.bbox.center.position.y = float(cy)
        d.bbox.size_x = float(w)
        d.bbox.size_y = float(h)
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = label
        hyp.hypothesis.score = 1.0  # VLM은 신뢰도를 주지 않는다
        d.results.append(hyp)
        msg.detections.append(d)
    return msg


class VlmNode(Node):
    """질문(또는 주기)마다 최신 영상 한 장으로 VLM을 호출한다."""

    def __init__(self):
        super().__init__('vlm_node')
        self.base_url = self.declare_parameter('base_url', 'http://localhost:11434/v1').value
        self.model = self.declare_parameter('model', 'qwen3.5:4b').value
        # API 키는 파라미터가 아니라 환경 변수 이름으로 받는다(로그·launch 파일에 남지 않게)
        key_env = self.declare_parameter('api_key_env', '').value
        self.api_key = os.environ.get(key_env) if key_env else None
        # 생각(thinking) 모드가 있는 모델에 보낼 값. 'none'이면 바로 답한다(34-2). 빈 값이면 보내지 않는다
        effort = self.declare_parameter('reasoning_effort', '').value
        self.extra = {'reasoning_effort': effort} if effort else {}
        self.timeout = self.declare_parameter('timeout', 60.0).value
        self.max_age = self.declare_parameter('max_age', 1.0).value
        period = self.declare_parameter('period', 0.0).value
        self.periodic_question = self.declare_parameter(
            'periodic_question', 'detect').value

        self.bridge = CvBridge()
        self.latest = None
        self.busy = threading.Lock()
        self.pub_answer = self.create_publisher(String, 'vlm/answer', 10)
        self.pub_det = self.create_publisher(Detection2DArray, 'vlm/detections', 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, 'image', self.on_image, qos)
        self.create_subscription(String, 'question', self.on_question, 10)
        if period > 0:
            self.create_timer(period, lambda: self.start(self.periodic_question))
        self.get_logger().info(f'VLM {self.model} @ {self.base_url}, 주기 {period} s')

    def on_image(self, msg):
        """가장 새 영상만 보관한다. 변환은 실제로 질문할 때 한다."""
        self.latest = msg

    def on_question(self, msg):
        """질문 토픽. 'detect'면 물체 상자를, 그 밖의 글은 자유 질문으로 처리한다."""
        self.start(msg.data.strip())

    def start(self, question):
        """호출 중이면 건너뛰고, 아니면 별도 스레드에서 VLM을 부른다."""
        if self.latest is None:
            self.get_logger().warn('아직 영상이 없습니다')
            return
        age = (self.get_clock().now() - Time.from_msg(self.latest.header.stamp)).nanoseconds
        if age / 1e9 > self.max_age:
            self.get_logger().warn(f'영상이 {age / 1e9:.1f} s 전 것이라 질문하지 않습니다')
            return
        if not self.busy.acquire(blocking=False):
            self.get_logger().info('이전 질문을 처리 중이라 건너뜁니다')
            return
        img = self.latest
        threading.Thread(target=self.work, args=(img, question), daemon=True).start()

    def work(self, img, question):
        """영상 한 장과 질문 하나로 VLM을 호출하고 결과를 발행한다."""
        try:
            bgr = self.bridge.imgmsg_to_cv2(img, desired_encoding='bgr8')
            detect = question == 'detect'
            prompt = DETECT_PROMPT if detect else question
            body = build_request(self.model, prompt, encode_image(bgr),
                                 max_tokens=1024 if detect else 256, extra=self.extra)
            t0 = time.perf_counter()
            text, usage, _ = ask(self.base_url, body, self.api_key, self.timeout)
            latency = time.perf_counter() - t0
            # 답이 나온 시점에 영상이 얼마나 오래된 것인지도 함께 알린다
            age = (self.get_clock().now() - Time.from_msg(img.header.stamp)).nanoseconds / 1e9
            out = {'question': question, 'answer': text, 'model': self.model,
                   'latency_s': round(latency, 3), 'image_age_s': round(age, 3),
                   'tokens': usage}
            if detect:
                try:
                    objs = parse_json(text)
                    if isinstance(objs, dict):
                        objs = objs.get('objects', [])
                    boxes = boxes_to_pixels(objs, img.width, img.height)
                except ValueError as e:
                    self.get_logger().warn(f'상자 JSON 해석 실패: {e}')
                    boxes = []
                self.pub_det.publish(make_detections(img.header, boxes))
                out['answer'] = [b[0] for b in boxes]
            self.pub_answer.publish(String(data=json.dumps(out, ensure_ascii=False)))
            self.get_logger().info(f'{latency:.2f} s, 영상 나이 {age:.2f} s | '
                                   f'{str(out["answer"])[:80]}')
        except Exception as e:  # 네트워크·서버 오류가 노드를 죽이지 않게 한다
            self.get_logger().error(f'VLM 호출 실패: {e}')
        finally:
            self.busy.release()


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = VlmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
