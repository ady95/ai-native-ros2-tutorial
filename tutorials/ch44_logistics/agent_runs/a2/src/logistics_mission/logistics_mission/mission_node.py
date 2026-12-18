"""물류 임무: 집하 지점 물품을 카메라+VLM으로 분류하고 구역으로 배송한다."""
import base64
import collections
import json
import math
import os
import signal
import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String

PLACES = {
    'P': (-2.0, -0.5, 0.0),
    'A': (1.8, -0.45, 0.0),
    'B': (0.5, 1.7, 90.0),
    'C': (-1.0, 1.6, 180.0),
    'R': (0.5, -1.7, -90.0),
}
ZONE_OF_KIND = {'suitcase': 'A', 'backpack': 'B', 'teddy_bear': 'C', 'other': 'R'}

UNLOAD_SEC = 2.5
NAV_TIMEOUT_SEC = 150.0
NAV_RETRIES = 3
VLM_VOTES = 3

PROMPT = (
    'A robot camera looks at one object standing on the floor. The object may be cropped by the image edges. '
    'Decide what it is using these visual rules:\n'
    '- suitcase: rigid hard-shell travel case with a smooth or ribbed shell, usually with VISIBLE WHEELS '
    'at the bottom and a zipper seam.\n'
    '- backpack: SOFT FABRIC bag with several zippered pockets, padded panels or straps, NO wheels.\n'
    '- teddy_bear: plush toy animal with fur, a head and limbs.\n'
    '- other: anything else (cardboard box, other objects, empty floor, etc.).\n'
    'First answer the observations, then the category. Reply as JSON: '
    '{"has_wheels": true|false, "material": "hard shell|soft fabric|fur|cardboard|other", '
    '"description": "<short>", "category": "suitcase|backpack|teddy_bear|other"}'
)


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def normalize_kind(text):
    t = str(text).lower().replace('_', ' ').replace('-', ' ')
    if 'teddy' in t or 'stuffed' in t:
        return 'teddy_bear'
    if 'backpack' in t or 'rucksack' in t:
        return 'backpack'
    if 'suitcase' in t or 'luggage' in t:
        return 'suitcase'
    return 'other'


class IoNode(Node):
    """센서/토픽 처리 노드. 별도 스레드의 executor에서 계속 spin한다."""

    def __init__(self):
        super().__init__('logistics_io')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.lock = threading.Lock()
        self.queue = collections.deque()
        self.seen = set()
        self.image = None
        self.image_time = 0.0
        self.cv = threading.Condition(self.lock)

        status_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                history=HistoryPolicy.KEEP_LAST, depth=50)
        self.status_pub = self.create_publisher(String, '/logistics/status', status_qos)
        arrival_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST, depth=50)
        self.create_subscription(String, '/pickup/arrival', self._on_arrival, arrival_qos)
        self.create_subscription(Image, '/camera/image_raw', self._on_image, qos_profile_sensor_data)

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep_sim(self, sec):
        end = self.now_sec() + sec
        while rclpy.ok() and self.now_sec() < end:
            time.sleep(0.05)

    def report(self, text):
        self.get_logger().info(f'STATUS {text}')
        self.status_pub.publish(String(data=text))

    def _on_arrival(self, msg):
        item = msg.data.strip()
        if not item:
            return
        with self.cv:
            if item in self.seen:
                return
            self.seen.add(item)
            self.queue.append(item)
            self.cv.notify_all()
        self.get_logger().info(f'arrival: {item}')

    def _on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8') or msg.height == 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        arr = arr.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            arr = arr[:, :, ::-1]
        with self.lock:
            self.image = np.ascontiguousarray(arr)
            self.image_time = self.now_sec()

    def next_arrival(self):
        with self.cv:
            while rclpy.ok() and not self.queue:
                self.cv.wait(timeout=0.2)
            return self.queue.popleft() if self.queue else None

    def fresh_jpeg(self, after, timeout=10.0):
        """sim 시간 `after` 이후에 들어온 프레임을 JPEG로 돌려 준다."""
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            with self.lock:
                if self.image is not None and self.image_time >= after:
                    img = self.image
                    break
            time.sleep(0.05)
        else:
            return None
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        return base64.b64encode(buf.tobytes()).decode() if ok else None


def ask_vlm(b64):
    url = os.environ.get('VLM_URL', 'http://127.0.0.1:11444').rstrip('/')
    body = {
        'model': os.environ.get('VLM_MODEL', 'qwen3.5:4b'),
        'stream': False, 'format': 'json', 'think': False,
        'options': {'temperature': 0},
        'messages': [{'role': 'user', 'content': PROMPT, 'images': [b64]}],
    }
    req = urllib.request.Request(f'{url}/api/chat', data=json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=90) as resp:
        content = json.loads(resp.read())['message']['content']
    data = json.loads(content)
    return normalize_kind(data.get('category', '')), str(data.get('description', ''))


class Mission:
    def __init__(self, io, nav):
        self.io = io
        self.nav = nav
        self.log = io.get_logger()

    def pose(self, name):
        x, y, deg = PLACES[name]
        qz, qw = yaw_to_quat(math.radians(deg))
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.nav.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = qz, qw
        return p

    def setup_nav2(self):
        nav = self.nav
        nav._waitForNodeToActivate('amcl')
        last = 0.0
        while rclpy.ok() and not nav.initial_pose_received:
            if time.monotonic() - last >= 2.5:
                nav.setInitialPose(self.pose('P'))
                last = time.monotonic()
            rclpy.spin_once(nav, timeout_sec=0.2)
        self.ensure_nav2_active()

    def _call(self, client, req, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self.nav, fut, timeout_sec=timeout)
        return fut.result()

    def _is_active(self, node_name):
        client = self.nav.create_client(GetState, f'/{node_name}/get_state')
        res = self._call(client, GetState.Request(), timeout=2.0)
        self.nav.destroy_client(client)
        return res is not None and res.current_state.id == 3

    def ensure_nav2_active(self):
        """초기 위치가 늦으면 Nav2 lifecycle bringup이 중단되므로, 필요하면 다시 시작시킨다."""
        names = ('planner_server', 'controller_server', 'behavior_server', 'bt_navigator')
        deadline = time.monotonic() + 20.0
        while rclpy.ok():
            if all(self._is_active(n) for n in names):
                return
            if time.monotonic() > deadline:
                self.log.warn('Nav2 not active; restarting lifecycle_manager_navigation')
                client = self.nav.create_client(
                    ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
                for command in (ManageLifecycleNodes.Request.RESET,
                                ManageLifecycleNodes.Request.STARTUP):
                    req = ManageLifecycleNodes.Request()
                    req.command = command
                    self._call(client, req, timeout=90.0)
                self.nav.destroy_client(client)
                deadline = time.monotonic() + 30.0
            time.sleep(0.5)

    def go(self, name):
        """name 위치로 이동. 성공 여부를 돌려 준다."""
        for attempt in range(NAV_RETRIES):
            if not rclpy.ok():
                return False
            self.nav.goToPose(self.pose(name))
            start = self.io.now_sec()
            while rclpy.ok() and not self.nav.isTaskComplete():
                if self.io.now_sec() - start > NAV_TIMEOUT_SEC:
                    self.log.warn(f'navigation to {name} timed out')
                    self.nav.cancelTask()
                time.sleep(0.05)
            if not rclpy.ok():
                self.nav.cancelTask()
                return False
            result = self.nav.getResult()
            if result == TaskResult.SUCCEEDED:
                return True
            self.log.warn(f'navigation to {name} failed ({result}), attempt {attempt + 1}')
            try:
                self.nav.clearAllCostmaps()
            except Exception:  # noqa: BLE001
                pass
            self.io.sleep_sim(2.0)
        return False

    def classify(self, item, arrived_at):
        votes = collections.Counter()
        errors = 0
        t = arrived_at + 1.0
        for _ in range(VLM_VOTES):
            b64 = self.io.fresh_jpeg(t)
            if b64 is None:
                errors += 1
                continue
            try:
                kind, desc = ask_vlm(b64)
                self.log.info(f'{item}: VLM -> {kind} ({desc})')
                votes[kind] += 1
            except Exception as e:  # noqa: BLE001
                errors += 1
                self.log.warn(f'VLM error: {e}')
            t = self.io.now_sec() + 0.3
        if not votes:
            return None
        return votes.most_common(1)[0][0]

    def handle(self, item):
        arrived_at = self.io.now_sec()
        kind = self.classify(item, arrived_at)
        if kind is None:
            self.io.report(f'FAILED {item} classification_error')
            return
        zone = ZONE_OF_KIND[kind]
        self.io.report(f'PICKED {item} {kind}')
        if self.go(zone):
            self.io.sleep_sim(UNLOAD_SEC)
            self.io.report(f'DELIVERED {item} {zone}')
        else:
            self.io.report(f'FAILED {item} navigation_failed')
        if not self.go('P'):
            self.log.error('could not return to P')

    def run(self):
        self.setup_nav2()
        if not self.go('P'):
            self.log.error('could not reach P at start')
        self.io.report('READY')
        while rclpy.ok():
            item = self.io.next_arrival()
            if item is None:
                break
            if item == 'END':
                self.io.report('DONE')
                break
            self.handle(item)
        while rclpy.ok():
            time.sleep(0.2)


def _install_shutdown_watchdog():
    def handler(signum, frame):
        killer = threading.Timer(4.0, lambda: os._exit(0))
        killer.daemon = True
        killer.start()
        threading.Thread(target=rclpy.try_shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)


def main():
    rclpy.init()
    _install_shutdown_watchdog()
    io = IoNode()
    executor = SingleThreadedExecutor()
    executor.add_node(io)
    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()

    nav = BasicNavigator(node_name='logistics_navigator')
    nav.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    try:
        Mission(io, nav).run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if rclpy.ok():
                nav.cancelTask()
        except Exception:  # noqa: BLE001
            pass
        executor.shutdown()
        nav.destroy_node()
        io.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
