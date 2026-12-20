"""46장 두 로봇의 동작(기술, skill). 실행기가 이 함수들만 부른다.

- 로봇팔(도메인 46): 45장 Arm(MoveIt 집기·흡착·천장 카메라)에 '손목 카메라로 적재판 찾기'와
  '적재판에 싣기'를 더했다
- 이동 로봇(도메인 47): Nav2 NavigateToPose로 구역·상하차 위치에 간다. 위치는 TF map → base_footprint

한 프로세스가 두 도메인에 붙기 위해 이동 로봇 쪽은 별도 rclpy Context를 만든다.
"""
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, PoseWithCovarianceStamped
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ch45_vision_arm'))
from arm import APPROACH, BOX, RELEASE_GAP, Arm  # noqa: E402
from pick_place_check import READY, TCP, tcp_at  # noqa: E402

from cell import DECK_Z, DOCK, ZONES  # noqa: E402

GOALS = dict(ZONES)
WRIST_HFOV = 1.2            # ur_suction45.urdf.xacro의 손목 카메라 수평 화각(rad)


class ArmSide(Arm):
    """45장 Arm + 이동 로봇 윗판에 놓기 + 안전 감시 상태."""

    def __init__(self):
        super().__init__()
        self.guard_state = 'OK'
        self.create_subscription(String, '/cell_guard/state',
                                 lambda m: setattr(self, 'guard_state', m.data), 10)
        self.guard_reset = self.create_client(Trigger, '/cell_guard/reset')
        self.wrist = None
        self.create_subscription(Image, '/wrist_camera/image',
                                 lambda m: setattr(self, 'wrist', m), 2)

    def fresh_wrist(self, timeout=10.0):
        now = self.get_clock().now().nanoseconds
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            im = self.wrist
            if im is not None and im.header.stamp.sec * 10**9 + im.header.stamp.nanosec > now:
                return self.bridge.imgmsg_to_cv2(im, 'bgr8')
        return None

    def find_tray(self, guess_xy, log, height=0.30):
        """손목 카메라로 자홍색 적재판을 찾아 그 중심의 월드 좌표를 돌려준다. 못 찾으면 None.

        이동 로봇의 위치 추정(AMCL)만 믿고 놓으면 상하차 위치에서 5~10 cm 빗나갔다(46-2).
        그래서 추정 위치 위 height(m)에서 내려다보고, 판의 바깥 윤곽(minAreaRect) 중심을 바닥 좌표로 바꾼다.
        판 위에 상자가 이미 있어도 바깥 윤곽은 그대로라 중심이 흔들리지 않는다.
        """
        ref = self.tcp_pose()
        code, _ = self.move_pose(tcp_at(ref, guess_xy[0], guess_xy[1], DECK_Z + height))
        log.append({'step': 'look at tray', 'ok': code == 1})
        img = self.fresh_wrist() if code == 1 else None
        if img is None:
            return None
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (140, 120, 60), (165, 255, 255))      # 자홍색
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        c = max(contours, key=cv2.contourArea)
        if cv2.contourArea(c) < 500:
            return None
        (u, v), _, _ = cv2.minAreaRect(c)
        xy = self.wrist_pixel_to_world(u, v, img.shape[1], img.shape[0], DECK_Z)
        log.append({'step': 'tray seen', 'ok': True, 'extra': [round(xy[0], 4), round(xy[1], 4)]})
        return xy

    def wrist_pixel_to_world(self, u, v, w, h, plane_z, hfov=WRIST_HFOV):
        """손목 카메라 픽셀 → 높이 plane_z 평면 위 점. Gazebo 카메라 링크는 x가 시선, y가 왼쪽, z가 위다."""
        f = (w / 2) / math.tan(hfov / 2)
        ray = np.array([1.0, -(u - w / 2) / f, -(v - h / 2) / f])
        t = self.tf_buffer.lookup_transform('world', 'wrist_camera_link', rclpy.time.Time()).transform
        q = t.rotation
        rot = np.array([
            [1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]])
        o = np.array([t.translation.x, t.translation.y, t.translation.z])
        d = rot @ ray
        p = o + (plane_z - o[2]) / d[2] * d
        return float(p[0]), float(p[1])

    def mobile_obstacle(self, pose, add=True):
        """MoveIt 장면에 이동 로봇(적재판 아래까지 상자 하나)을 넣는다. 팔이 로봇을 치지 않게."""
        co = CollisionObject()
        co.header.frame_id, co.id = 'world', 'mobile_robot'
        co.operation = CollisionObject.ADD if add else CollisionObject.REMOVE
        if add:
            x, y, yaw = pose
            co.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                                dimensions=[0.30, 0.30, DECK_Z - 0.01]))
            body = Pose()
            # 몸체 중심은 base_footprint보다 0.064 m 뒤 (TurtleBot3 Waffle Pi 모델)
            body.position.x = x - 0.064 * math.cos(yaw)
            body.position.y = y - 0.064 * math.sin(yaw)
            body.position.z = (DECK_Z - 0.01) / 2
            body.orientation.z, body.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            co.primitive_poses.append(body)
        s = PlanningScene(is_diff=True)
        s.world.collision_objects.append(co)
        return self.scene(s)

    def place_at(self, xy, surface_z, log):
        """들고 있는 상자를 높이 surface_z 면 위 (x, y)에 내려놓고 준비 자세로 돌아간다."""
        ref = self.tcp_pose()
        ok = True
        for label, z in (('above deck', surface_z + BOX + APPROACH),
                         ('lower', surface_z + BOX + RELEASE_GAP)):
            w = time.monotonic()
            pose = tcp_at(ref, xy[0], xy[1], z)
            code, extra = self.move_pose(pose) if label == 'above deck' else \
                self.move_straight(pose)
            log.append({'step': label, 'ok': code == 1, 'extra': extra,
                        'wall_s': round(time.monotonic() - w, 2)})
            ok = ok and code == 1
            if not ok:
                break
        self.suction(False)
        self.drop_held()
        self.settle(1.0)
        if ok:
            self.move_straight(tcp_at(ref, xy[0], xy[1], surface_z + BOX + APPROACH))
        code, _ = self.move_joints(READY)
        log.append({'step': 'ready again', 'ok': code == 1})
        return ok

    def drop_held(self):
        d = AttachedCollisionObject(link_name=TCP)
        d.object.id, d.object.operation = 'held_box', CollisionObject.REMOVE
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(d)
        self.scene(s)

    def reset_guard(self):
        if not self.guard_reset.wait_for_service(timeout_sec=2.0):
            return False
        fut = self.guard_reset.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        return fut.done()


class MobileSide:
    """이동 로봇: 별도 Context(도메인 47)의 노드와 실행기를 스레드로 돌린다."""

    def __init__(self, domain=47):
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = Node('cell_mobile', context=self.ctx)
        self.nav = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.nomotion = self.node.create_client(Empty, '/request_nomotion_update')
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self.node)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.thread = threading.Thread(target=self.ex.spin, daemon=True)
        self.thread.start()

    def wait_ready(self, timeout=120):
        t0 = time.monotonic()
        ok = self.nav.wait_for_server(timeout_sec=timeout)
        while self.pose() is None and time.monotonic() - t0 < timeout:
            time.sleep(0.2)
        return ok and self.pose() is not None

    def pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except Exception:
            return None
        return (t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w))

    def set_initial_pose(self, x, y, yaw, timeout=20.0):
        """AMCL에 지금 위치를 알려 준다(평가에서 로봇을 순간 이동시킨 뒤에 쓴다)."""
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.0025
        msg.pose.covariance[35] = 0.003
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.initial.publish(msg)
            time.sleep(1.0)
            p = self.pose()
            if p and math.dist(p[:2], (x, y)) < 0.02 and abs(math.remainder(p[2] - yaw, math.tau)) < 0.03:
                return True
        return False

    def go(self, x, y, yaw, timeout=180.0):
        """목표까지 Nav2로 간다. 반환: (성공 여부, 걸린 시간 s)."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        t0 = time.monotonic()
        fut = self.nav.send_goal_async(goal)
        while not fut.done() and time.monotonic() - t0 < 10:
            time.sleep(0.05)
        handle = fut.result() if fut.done() else None
        if handle is None or not handle.accepted:
            return False, round(time.monotonic() - t0, 1)
        res = handle.get_result_async()
        while not res.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.1)
        if not res.done():
            handle.cancel_goal_async()
            return False, round(time.monotonic() - t0, 1)
        return res.result().status == 4, round(time.monotonic() - t0, 1)   # 4 = SUCCEEDED

    def go_zone(self, zone):
        x, y = GOALS[zone]
        return self.go(x, y, 0.0)

    def go_dock(self, settle=5):
        """상하차 위치로 간다. 도착한 뒤 제자리 위치 추정(AMCL nomotion update)을 몇 번 더 돌린다.

        AMCL은 움직여야 갱신된다. 주행 직후의 추정은 수 cm 틀릴 수 있어, 서 있는 채로 갱신을 요청해 다듬는다.
        """
        ok, dt = self.go(*DOCK)
        for _ in range(settle if ok else 0):
            fut = self.nomotion.call_async(Empty.Request())
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 2:
                time.sleep(0.05)
            time.sleep(0.3)
        return ok, dt

    def close(self):
        self.ex.shutdown()
        self.thread.join(timeout=2)
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.ctx)

