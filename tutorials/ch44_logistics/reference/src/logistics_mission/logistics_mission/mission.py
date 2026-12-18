"""44장 기준 답안: 집하 지점(P)에 온 물품을 VLM으로 분류해 구역으로 배송한다.

평가기를 검증하려고 사람이 만든 답안이다. 에이전트에게는 주지 않는다.
"""
import base64
import json
import math
import os
import time
import urllib.request

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

PLACES = {  # 이름: (x, y, 방향(도))
    'P': (-2.0, -0.5, 0.0),
    'A': (1.8, -0.45, 0.0),
    'B': (0.5, 1.7, 90.0),
    'C': (-1.0, 1.6, 180.0),
    'R': (0.5, -1.7, -90.0),
}
ITEM_XY = (-1.3, -0.5)      # 물품이 놓이는 고정 위치
ZONE_OF = {'suitcase': 'A', 'backpack': 'B', 'teddy_bear': 'C', 'other': 'R'}
QUESTION = (
    'This image is from a small warehouse robot camera. Which item is on the floor in front '
    'of the robot? Answer with JSON {"item": one of ["suitcase", "backpack", "teddy_bear", '
    '"other"]}. Use other if it is something else.')


def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


class Mission:
    def __init__(self):
        self.nav = BasicNavigator(node_name='logistics_mission')
        latched = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.nav.create_publisher(String, '/logistics/status', latched)
        self.arrivals = []
        self.image = None
        self.pose = None            # AMCL 추정 (x, y, 방향(rad))
        self.nav.create_subscription(String, '/pickup/arrival',
                                     lambda m: self.arrivals.append(m.data), 10)
        self.nav.create_subscription(Image, '/camera/image_raw', self.on_image,
                                     qos_profile_sensor_data)
        self.nav.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.bridge = CvBridge()
        self.vlm_url = os.environ.get('VLM_URL', 'http://127.0.0.1:11444') + '/api/chat'
        self.vlm_model = os.environ.get('VLM_MODEL', 'qwen3.5:4b')

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))

    def on_image(self, msg):
        self.image = (time.monotonic(), msg)

    def say(self, text):
        self.status.publish(String(data=text))
        self.nav.get_logger().info(text)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end and rclpy.ok():
            rclpy.spin_once(self.nav, timeout_sec=0.05)

    def localize(self):
        # AMCL이 준비되기 전에 보낸 초기 위치는 버려진다 → /amcl_pose가 올 때까지 2초마다 다시 보낸다
        x, y, yaw = PLACES['P']
        while self.pose is None:
            self.nav.setInitialPose(make_pose(self.nav, x, y, yaw))
            self.spin_for(2.0)

    def go(self, name):
        x, y, yaw = PLACES[name]
        for _ in range(3):           # bt_navigator 활성 전 거절, 일시적 실패에 대비해 세 번까지
            if not self.nav.goToPose(make_pose(self.nav, x, y, yaw)):
                self.spin_for(1.0)
                continue
            while not self.nav.isTaskComplete():
                pass
            if self.nav.getResult() == TaskResult.SUCCEEDED:
                return True
        return False

    def face_item(self):
        """P 도착 허용 오차(위치·방향) 때문에 물품이 화면 끝에 걸리지 않도록 물품 쪽으로 돈다."""
        x, y, yaw = self.pose
        d = math.atan2(ITEM_XY[1] - y, ITEM_XY[0] - x) - yaw
        d = math.atan2(math.sin(d), math.cos(d))
        if abs(d) > math.radians(5) and self.nav.spin(spin_dist=d, time_allowance=10):
            while not self.nav.isTaskComplete():
                pass

    def classify(self):
        t0 = time.monotonic()
        self.spin_for(1.0)          # 물품이 놓인 뒤의 영상을 받기 위해 잠시 기다린다
        while self.image is None or self.image[0] < t0 + 0.5:
            self.spin_for(0.1)
        frame = self.bridge.imgmsg_to_cv2(self.image[1], 'bgr8')
        jpg = base64.b64encode(cv2.imencode('.jpg', frame)[1].tobytes()).decode()
        body = {'model': self.vlm_model, 'stream': False, 'format': 'json', 'think': False,
                'options': {'temperature': 0},
                'messages': [{'role': 'user', 'content': QUESTION, 'images': [jpg]}]}
        for _ in range(3):
            try:
                req = urllib.request.Request(self.vlm_url, json.dumps(body).encode(),
                                             {'Content-Type': 'application/json'})
                with urllib.request.urlopen(req, timeout=120) as r:
                    item = json.loads(json.load(r)['message']['content']).get('item')
                if item in ZONE_OF:
                    return item
            except (OSError, ValueError, KeyError) as e:
                self.nav.get_logger().warn(f'VLM error: {e}')
        return 'other'

    def run(self):
        self.localize()
        self.nav.waitUntilNav2Active(localizer='amcl')
        self.go('P')
        self.say('READY')
        while True:
            while not self.arrivals:
                self.spin_for(0.1)
            parcel = self.arrivals.pop(0)
            if parcel == 'END':
                self.say('DONE')
                return
            self.face_item()
            item = self.classify()
            zone = ZONE_OF[item]
            self.say(f'PICKED {parcel} {item}')
            if self.go(zone):
                self.spin_for(2.5)          # 하역: 2초 이상 멈춘다
                self.say(f'DELIVERED {parcel} {zone}')
            else:
                self.say(f'FAILED {parcel} navigation to {zone}')
            self.go('P')


def main():
    rclpy.init()
    m = Mission()
    try:
        m.run()
        m.spin_for(1e9)            # DONE 뒤에도 떠 있는다(보고 토픽 유지)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
