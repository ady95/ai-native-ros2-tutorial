"""물류 임무 노드: 도착 알림 → 카메라+VLM으로 종류 판단 → 구역 배송 → P 복귀."""
import math
import os
import queue
import signal
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.srv import ManageLifecycleNodes
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from lifecycle_msgs.srv import GetState
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from logistics_mission.classifier import classify_once, vote
from logistics_mission.zones import PLACES, angle_diff, item_bearing, yaw_rad, zone_for

UNLOAD_SEC = 2.5          # 하역 정지 시간 (시뮬레이션 시간)
NAV_RETRIES = 3
NAV_TIMEOUT_SEC = 180.0   # 목표 하나당 (시뮬레이션 시간)
VOTES = 1            # classify_once가 시점 변형 3개로 이미 다수결한다
STOP = threading.Event()
AIM_TOL = math.radians(1.5)   # 물품 조준 허용 오차
FORCE_EXIT_SEC = 6.0       # 종료 신호 후 강제 종료까지
AIM_TIMEOUT_SEC = 20.0
AIM_GAIN, AIM_MIN_W, AIM_MAX_W = 1.5, 0.15, 0.6   # 회전 속도[rad/s] = 이득 x 오차, 상·하한
ZONE_TOL = 0.3           # 구역 도착 확인 허용 오차 (요구: 중심 0.4 m)


def alive():
    return rclpy.ok() and not STOP.is_set()


class MissionNode(Node):
    def __init__(self):
        super().__init__('logistics_mission',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        status_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                history=HistoryPolicy.KEEP_LAST)
        self.status_pub = self.create_publisher(String, '/logistics/status', status_qos)
        arrival_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE,
                                 history=HistoryPolicy.KEEP_LAST)
        self.arrivals = queue.Queue()
        self.seen_ids = set()
        self.create_subscription(String, '/pickup/arrival', self._on_arrival, arrival_qos)
        self.create_subscription(Image, '/camera/image_raw', self._on_image, qos_profile_sensor_data)
        # 속도 평활기 → 충돌 감시기를 거쳐 /cmd_vel로 나간다(Nav2 동작 서버와 같은 경로)
        self.cmd_vel_pub = self.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
        self.latest_image = None
        self.image_count = 0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = None

    def pause(self, sec):
        """대기하는 동안에도 navigator 노드를 돌려 그 파라미터·서비스가 응답하게 한다."""
        if self.nav is not None and alive():
            rclpy.spin_once(self.nav, timeout_sec=sec)
        else:
            time.sleep(sec)

    def _on_arrival(self, msg):
        item = msg.data.strip()
        if not item:
            return
        if item != 'END':
            if item in self.seen_ids:
                return
            self.seen_ids.add(item)
        self.get_logger().info(f'arrival: {item}')
        self.arrivals.put(item)

    def _on_image(self, msg):
        self.latest_image = msg
        self.image_count += 1

    def rotate(self, wz):
        """제자리 회전 속도 명령(rad/s). 0이면 정지."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.angular.z = float(wz)
        self.cmd_vel_pub.publish(msg)

    def status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(f'STATUS {text}')

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def sim_sleep(self, sec):
        end = self.get_clock().now().nanoseconds + int(sec * 1e9)
        while alive() and self.get_clock().now().nanoseconds < end:
            self.pause(0.05)

    def snapshot_jpeg(self):
        msg = self.latest_image
        if msg is None:
            return None
        arr = np.frombuffer(bytes(msg.data), np.uint8)
        if msg.encoding in ('rgb8', 'bgr8'):
            img = arr.reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        elif msg.encoding == 'mono8':
            img = arr.reshape(msg.height, msg.step)[:, :msg.width]
        else:
            return None
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 92])
        return buf.tobytes() if ok else None

    def classify_current_view(self):
        """도착 이후의 새 프레임 여러 장을 VLM에 묻고 다수결. 실패하면 None."""
        labels = []
        deadline = time.monotonic() + 90.0
        start_count = self.image_count
        attempts = 0
        while alive() and len(labels) < VOTES and time.monotonic() < deadline and attempts < 8:
            # 도착 알림 직후 이미 최신인 프레임을 쓰되, 매 시도마다 새 프레임을 기다린다
            seen = self.image_count
            t_wait = time.monotonic() + 3.0
            while alive() and self.image_count <= seen and time.monotonic() < t_wait:
                self.pause(0.05)
            jpg = self.snapshot_jpeg()
            attempts += 1
            if jpg is None:
                continue
            try:
                label, desc = classify_once(jpg)
            except Exception as exc:  # 네트워크·JSON 오류
                self.get_logger().warn(f'VLM error: {exc}')
                self.pause(1.0)
                continue
            self.get_logger().info(f'VLM -> {label} ({desc})')
            labels.append(label)
            self.pause(0.3)
        if start_count == self.image_count:
            self.get_logger().warn('no new camera frames while classifying')
        return vote(labels)


def make_goal(nav, name):
    x, y, _ = PLACES[name]
    yaw = yaw_rad(name)
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.header.stamp = nav.get_clock().now().to_msg()
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.orientation.w = math.cos(yaw / 2)
    return goal


def go_to(node, nav, name, retries=NAV_RETRIES):
    """name 장소로 이동. 성공 여부를 반환한다."""
    for attempt in range(1, retries + 1):
        if not alive():
            return False
        nav.goToPose(make_goal(nav, name))
        t0 = node.get_clock().now().nanoseconds
        while alive() and not nav.isTaskComplete():
            if (node.get_clock().now().nanoseconds - t0) / 1e9 > NAV_TIMEOUT_SEC:
                node.get_logger().warn(f'nav to {name} timed out; cancel')
                nav.cancelTask()
        # isTaskComplete가 spin하므로 별도 sleep은 필요 없다
        if not alive():
            nav.cancelTask()
            return False
        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            return True
        node.get_logger().warn(f'nav to {name} failed ({result}), attempt {attempt}/{retries}')
        try:
            nav.clearAllCostmaps()
        except Exception:
            pass
        node.sim_sleep(2.0)
    return False


def at_place(node, name, tol):
    pose = node.robot_pose()
    if pose is None:
        return False
    x, y, _ = PLACES[name]
    return math.hypot(pose[0] - x, pose[1] - y) <= tol


def activate_nav(node, nav):
    while alive() and node_state(nav, 'amcl') != 'active':
        node.pause(1.0)
    x, y, _ = PLACES['P']
    init = make_goal(nav, 'P')
    nav.setInitialPose(init)
    last = time.monotonic()
    while alive() and not nav.initial_pose_received:
        rclpy.spin_once(nav, timeout_sec=0.1)
        if time.monotonic() - last >= 2.5:   # 너무 자주 보내면 AMCL이 계속 초기화된다
            init.header.stamp = nav.get_clock().now().to_msg()
            nav.initial_pose = init
            nav._setInitialPose()
            last = time.monotonic()
    ensure_navigation_active(node, nav)


_clients = {}


def _client(nav, srv_type, name):
    key = (srv_type, name)
    if key not in _clients:
        _clients[key] = nav.create_client(srv_type, name)
    return _clients[key]


def node_state(nav, name):
    client = _client(nav, GetState, f'/{name}/get_state')
    if not client.wait_for_service(timeout_sec=1.0):
        return 'unavailable'
    future = client.call_async(GetState.Request())
    rclpy.spin_until_future_complete(nav, future, timeout_sec=10.0)
    return future.result().current_state.label if future.result() else 'unknown'


def manage_lifecycle(nav, command):
    client = _client(nav, ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
    if not client.wait_for_service(timeout_sec=5.0):
        return False
    req = ManageLifecycleNodes.Request()
    req.command = command
    future = client.call_async(req)
    rclpy.spin_until_future_complete(nav, future, timeout_sec=90.0)
    return bool(future.result() and future.result().success)


def ensure_navigation_active(node, nav):
    """Nav2가 초기 위치 없이 기동에 실패해 멈춰 있으면 수명주기를 초기화해 다시 올린다."""
    recoveries = 0
    t_wait = time.monotonic()
    while alive():
        if node_state(nav, 'bt_navigator') == 'active' and node_state(nav, 'planner_server') == 'active':
            return
        if time.monotonic() - t_wait > 15.0 and recoveries < 4:
            recoveries += 1
            node.get_logger().warn(f'Nav2 not active; lifecycle reset+startup (try {recoveries})')
            manage_lifecycle(nav, ManageLifecycleNodes.Request.RESET)
            manage_lifecycle(nav, ManageLifecycleNodes.Request.STARTUP)
            t_wait = time.monotonic()
        node.pause(1.0)


def align_heading(node, nav):
    """P에서 방향 0도로 서도록 제자리 회전으로 남은 방향 오차를 줄인다."""
    pose = node.robot_pose()
    if pose is None:
        return
    err = angle_diff(yaw_rad('P'), pose[2])
    if abs(err) < 0.08:
        return
    nav.spin(spin_dist=err, time_allowance=15)
    t0 = time.monotonic()
    while alive() and not nav.isTaskComplete():
        if time.monotonic() - t0 > 40.0:
            nav.cancelTask()
    node.sim_sleep(0.5)


def return_to_p(node, nav):
    pose = node.robot_pose()
    if pose is not None:
        x, y, yaw = pose
        px, py, _ = PLACES['P']
        if math.hypot(x - px, y - py) < 0.15 and abs(angle_diff(yaw, 0.0)) < 0.12:
            return True
    ok = go_to(node, nav, 'P')
    if ok:
        align_heading(node, nav)
    else:
        node.get_logger().error('could not return to P')
    return ok


def aim_at_item(node):
    """물품이 화면 중앙에 오도록 제자리 회전한다. 가장자리에 걸려 잘리면 분류가 크게 흔들린다.

    Nav2 spin 동작은 작은 각도에서 목표를 크게 넘겨(5도 → 10도) 진동하므로,
    현재 방향 오차로 속도를 정하는 폐루프로 직접 돌린다.
    """
    t_end = node.get_clock().now().nanoseconds + int(AIM_TIMEOUT_SEC * 1e9)
    settled = 0
    while alive() and node.get_clock().now().nanoseconds < t_end:
        pose = node.robot_pose()
        if pose is None:
            node.pause(0.05)
            continue
        err = item_bearing(*pose)
        if abs(err) < AIM_TOL:
            settled += 1
            if settled >= 5:     # 멈춘 뒤에도 오차가 허용 안에 있어야 끝낸다
                break
            node.rotate(0.0)
        else:
            settled = 0
            wz = min(AIM_MAX_W, max(AIM_MIN_W, AIM_GAIN * abs(err)))
            node.rotate(math.copysign(wz, err))
        node.pause(0.05)
    for _ in range(3):
        node.rotate(0.0)
        node.pause(0.05)
    node.sim_sleep(1.0)   # 회전 직후의 흐린 프레임을 피한다
    pose = node.robot_pose()
    if pose is not None:
        node.get_logger().info(f'aim: item bearing {math.degrees(item_bearing(*pose)):.1f} deg')


def handle_item(node, nav, item):
    aim_at_item(node)
    kind = node.classify_current_view()
    if not alive():
        return
    if kind is None:
        node.status(f'FAILED {item} classification_failed')
        return
    node.status(f'PICKED {item} {kind}')
    zone = zone_for(kind)
    reached = go_to(node, nav, zone)
    if not alive():
        return
    if not reached:
        node.status(f'FAILED {item} navigation_to_{zone}_failed')
        return
    if not at_place(node, zone, ZONE_TOL):
        node.get_logger().warn(f'not within {ZONE_TOL} m of zone {zone}')
    node.sim_sleep(UNLOAD_SEC)
    node.status(f'DELIVERED {item} {zone}')


def run(node, nav):
    activate_nav(node, nav)
    if not alive():
        return
    return_to_p(node, nav)
    node.status('READY')
    while alive():
        try:
            item = node.arrivals.get_nowait()
        except queue.Empty:
            node.pause(0.1)
            continue
        if item == 'END':
            node.status('DONE')
            return
        # 도착 직후 로봇이 P에서 정렬되도록(복귀 직후라면) 잠깐 안정화
        node.sim_sleep(0.5)
        handle_item(node, nav, item)
        if alive():
            return_to_p(node, nav)


def _on_stop_signal(*_):
    STOP.set()
    # 정리 중 어디선가 막혀도 launch의 종료 제한(10초) 안에 끝나도록 한다
    watchdog = threading.Timer(FORCE_EXIT_SEC, os._exit, args=(0,))
    watchdog.daemon = True
    watchdog.start()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _on_stop_signal)
    signal.signal(signal.SIGTERM, _on_stop_signal)
    node = MissionNode()
    nav = BasicNavigator(node_name='logistics_navigator')
    nav.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    node.nav = nav
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        run(node, nav)
        # DONE 이후에도 노드는 떠 있는다(상태 토픽 유지)
        while alive():
            node.pause(0.1)
    finally:
        try:
            if not nav.isTaskComplete():
                nav.cancelTask()   # 종료 시 진행 중이던 주행을 멈춘다
        except Exception:
            pass
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        nav.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
