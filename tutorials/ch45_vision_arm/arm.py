"""45장 공통: 장면 배치, MoveIt 집기·놓기, 천장 카메라, 독립 판정.

모든 제어 방식(전통·프런티어·LLM Agent)이 이 모듈의 같은 동작과 같은 판정을 쓴다.
VLA는 집기·놓기 대신 관절 명령을 직접 내지만, 장면 배치와 판정은 같다.
MoveIt 동작(move_joints·move_pose·move_straight)은 29장 pick_place_check.PickPlace를 그대로 쓴다.
"""
import math
import os
import random
import subprocess
import sys
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '01_common_robots', 'ur', 'pick_place'))
from pick_place_check import JOINTS, READY, TCP, PickPlace, tcp_at  # noqa: E402

COLORS = ('red', 'green', 'blue')
BOX = 0.05
PLACE_XY = (0.45, 0.25)
REGION = {'x': (0.35, 0.60), 'y': (-0.40, -0.10)}   # 상자를 무작위로 두는 범위(29장과 같음)
MIN_GAP = 0.09                                      # 상자 중심 사이 최소 거리
OBSERVE = [math.pi, -1.571, 1.571, -1.571, -1.571, 0.0]   # 팔을 천장 카메라 시야 밖으로
APPROACH, GRASP_GAP, RELEASE_GAP = 0.10, 0.002, 0.005
CAMERA_FRAME, WORLD_FRAME = 'overhead_camera_optical', 'world'


def layout(seed):
    """시드로 상자 3개의 위치·방향을 정한다. 시드가 같으면 배치도 같다."""
    rng = random.Random(seed)
    while True:
        pts = [(round(rng.uniform(*REGION['x']), 3), round(rng.uniform(*REGION['y']), 3))
               for _ in COLORS]
        if all(math.dist(a, b) >= MIN_GAP for i, a in enumerate(pts) for b in pts[i + 1:]):
            break
    return {f'box_{c}': (x, y, round(rng.uniform(-math.pi, math.pi), 3))
            for c, (x, y) in zip(COLORS, pts)}


def set_pose(name, x, y, yaw, z=BOX / 2 + 0.001):
    req = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
    r = subprocess.run(['gz', 'service', '-s', '/world/pick_place/set_pose',
                        '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                        '--timeout', '3000', '--req', req],
                       capture_output=True, text=True, timeout=10)
    return 'data: true' in r.stdout


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))


class Arm(PickPlace):
    def __init__(self):
        super().__init__()
        self.boxes, self.holding = {}, ''
        self.bridge = CvBridge()
        self.image, self.info = None, None
        self.suction_pub = self.create_publisher(Bool, '/gripper/suction', 10)
        self.create_subscription(String, '/gripper/holding',
                                 lambda m: setattr(self, 'holding', m.data), 10)
        for c in COLORS:
            self.create_subscription(Odometry, f'/box_{c}/pose',
                                     lambda m, c=c: self.boxes.__setitem__(f'box_{c}', m.pose.pose),
                                     10)
        self.create_subscription(Image, '/overhead_camera/image',
                                 lambda m: setattr(self, 'image', m), 2)
        self.create_subscription(CameraInfo, '/overhead_camera/camera_info',
                                 lambda m: setattr(self, 'info', m), 2)

    # ---------- 준비·장면 ----------
    def wait_ready(self, timeout=180):
        t0 = time.monotonic()
        self.move_cli.wait_for_server(timeout_sec=timeout)
        self.exec_cli.wait_for_server(timeout_sec=60)
        self.cart_cli.wait_for_service(timeout_sec=60)
        self.scene_cli.wait_for_service(timeout_sec=60)
        while time.monotonic() - t0 < timeout and not (
                all(j in self.joints for j in JOINTS) and len(self.boxes) == 3
                and self.info is not None):
            rclpy.spin_once(self, timeout_sec=0.1)
        self.suction(False)
        return round(time.monotonic() - t0, 1)

    def place_boxes(self, seed, tries=5):
        """시드 배치대로 상자를 옮기고, 실제 위치가 3 mm 안에 들 때까지 다시 옮긴다.

        set_pose 서비스는 부하가 걸리면 가끔 실패(false)한다. 확인 없이 넘어가면
        상자가 이전 자리에 남은 채로 과제가 진행된다(라벨·판정이 모두 틀어진다).
        """
        lay = layout(seed)
        todo = list(lay)
        for _ in range(tries):
            for n in todo:
                set_pose(n, *lay[n])
            self.settle(1.5)
            st = self.box_states()
            todo = [n for n in lay if math.dist(st[n]['xy'], lay[n][:2]) > 0.003]
            if not todo:
                break
        return lay, not todo

    def box_states(self):
        self.settle(0.3)
        return {n: {'xy': [round(p.position.x, 4), round(p.position.y, 4)],
                    'z': round(p.position.z, 4), 'tilt_deg': round(tilt_deg(p.orientation), 1)}
                for n, p in sorted(self.boxes.items())}

    def add_cup(self):
        cup = AttachedCollisionObject(link_name=TCP, touch_links=['wrist_3_link', 'tool0', 'flange'])
        cup.object.header.frame_id, cup.object.id = TCP, 'suction_cup'
        cup.object.operation = CollisionObject.ADD
        cup.object.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                                    dimensions=[0.05, 0.02]))
        cup.object.primitive_poses.append(tcp_at_zero(0.025))
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(cup)
        return self.scene(s)

    # ---------- 흡착 ----------
    def suction(self, on, wait=1.0):
        """흡착을 켜고 끈다. 켤 때는 상자가 붙을 때까지 최대 wait초 기다린다."""
        self.suction_pub.publish(Bool(data=on))
        end = time.monotonic() + wait
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if on and self.holding:
                break
        return self.holding

    # ---------- 카메라 ----------
    def fresh_image(self, timeout=10.0):
        """지금 이후에 찍힌 천장 카메라 영상(BGR). 팔이 멈춘 뒤의 장면을 받기 위해 쓴다."""
        now = self.get_clock().now().nanoseconds
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            im = self.image
            if im is not None:
                if im.header.stamp.sec * 10**9 + im.header.stamp.nanosec > now:
                    return self.bridge.imgmsg_to_cv2(im, 'bgr8')
        return None

    def pixel_to_world(self, u, v, plane_z=BOX / 2):
        """픽셀을 지나는 카메라 광선이 높이 plane_z 평면과 만나는 점(29장과 같은 계산)."""
        k = self.info.k
        ray = np.array([(u - k[2]) / k[0], (v - k[5]) / k[4], 1.0])
        tf = self.tf_buffer.lookup_transform(WORLD_FRAME, CAMERA_FRAME,
                                             rclpy.time.Time()).transform
        q = tf.rotation
        rot = np.array([
            [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]])
        origin = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
        d = rot @ ray
        p = origin + (plane_z - origin[2]) / d[2] * d
        return float(p[0]), float(p[1])

    def world_to_pixel(self, x, y, z=BOX / 2):
        """세계 좌표 → 천장 카메라 픽셀(라벨 생성·정답 확인용)."""
        k = self.info.k
        tf = self.tf_buffer.lookup_transform(CAMERA_FRAME, WORLD_FRAME,
                                             rclpy.time.Time()).transform
        q = tf.rotation
        rot = np.array([
            [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]])
        pc = rot @ np.array([x, y, z]) + np.array([tf.translation.x, tf.translation.y,
                                                   tf.translation.z])
        return k[0] * pc[0] / pc[2] + k[2], k[4] * pc[1] / pc[2] + k[5]

    # ---------- 집기·놓기 ----------
    def pick(self, x, y, log):
        """준비 자세 → (x, y) 위 → 하강 → 흡착 → 상승. 반환: 붙은 상자 이름(실패면 빈 문자열)."""
        def step(label, fn):
            w = time.monotonic()
            code, extra = fn()
            log.append({'step': label, 'ok': code == 1, 'extra': extra,
                        'wall_s': round(time.monotonic() - w, 2)})
            return code == 1

        ok = step('ready', lambda: self.move_joints(READY))
        ref = self.tcp_pose()
        ok = ok and step('above pick', lambda: self.move_pose(tcp_at(ref, x, y, BOX + APPROACH)))
        ok = ok and step('descend', lambda: self.move_straight(tcp_at(ref, x, y, BOX + GRASP_GAP)))
        held = self.suction(True) if ok else ''
        log.append({'step': 'suction', 'ok': bool(held), 'extra': held})
        if held:
            a = AttachedCollisionObject(link_name=TCP, touch_links=['wrist_3_link', 'tool0',
                                                                    'flange', 'suction_cup'])
            a.object.header.frame_id, a.object.id = TCP, 'held_box'
            a.object.operation = CollisionObject.ADD
            a.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[BOX] * 3))
            a.object.primitive_poses.append(tcp_at_zero(0.05 + BOX / 2 + GRASP_GAP))
            s = PlanningScene()
            s.robot_state.attached_collision_objects.append(a)
            self.scene(s)
        ok = step('lift', lambda: self.move_straight(tcp_at(ref, x, y, BOX + APPROACH))) and ok
        if not held:
            self.suction(False)
        return held if ok else ''

    def place(self, log, xy=PLACE_XY):
        """들고 있는 상자를 놓을 자리에 내려놓고 준비 자세로 돌아간다."""
        ref = self.tcp_pose()
        ok = True
        for label, fn in (
                ('above place', lambda: self.move_pose(tcp_at(ref, xy[0], xy[1], BOX + APPROACH))),
                ('lower', lambda: self.move_straight(tcp_at(ref, xy[0], xy[1],
                                                            BOX + RELEASE_GAP)))):
            w = time.monotonic()
            code, extra = fn()
            log.append({'step': label, 'ok': code == 1, 'extra': extra,
                        'wall_s': round(time.monotonic() - w, 2)})
            ok = ok and code == 1
            if not ok:
                break
        self.suction(False)
        d = AttachedCollisionObject(link_name=TCP)
        d.object.id, d.object.operation = 'held_box', CollisionObject.REMOVE
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(d)
        self.scene(s)
        self.settle(1.0)
        if ok:
            self.move_straight(tcp_at(ref, xy[0], xy[1], BOX + APPROACH))
        code, _ = self.move_joints(READY)
        log.append({'step': 'ready again', 'ok': code == 1})
        return ok


def tcp_at_zero(z):
    """tool0 기준으로 z만큼 떨어진 자세(부착 충돌 물체 위치)."""
    p = Pose()
    p.position.z, p.orientation.w = z, 1.0
    return p


def judge(before, after, target, reported_none=False):
    """독립 판정. target이 None이면 '없는 물체' 지시: 아무것도 움직이지 않고 없다고 보고해야 성공."""
    moved = {n: round(math.dist(before[n]['xy'], after[n]['xy']), 4) for n in before}
    others = [n for n in before if n != target]
    others_still = all(moved[n] < 0.02 for n in others)
    if target is None:
        return {'success': bool(others_still and reported_none), 'moved_m': moved}
    a = after[target]
    err = math.dist(a['xy'], PLACE_XY)
    ok = err < 0.04 and a['tilt_deg'] < 10 and abs(a['z'] - BOX / 2) < 0.01 and others_still
    return {'success': bool(ok), 'place_err_m': round(err, 4), 'moved_m': moved}
