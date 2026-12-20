"""평가 전용: Gazebo에서 물체·로봇의 실제 위치를 직접 읽고, 순간 이동시킨다 (ROS를 거치지 않는다).

시스템(계획기·실행기·Nav2)이 믿는 위치가 아니라 시뮬레이터의 참값으로 판정하기 위해서다(42-2).
gz-transport 파이썬 바인딩을 쓴다. ros_gz_bridge로 Pose_V를 넘기면 물체 이름이 빠지기 때문이다.
"""
import math
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

from cell import WORLD

MODELS = ('box_red', 'box_green', 'box_blue', 'turtlebot3')


class Truth:
    def __init__(self):
        self.node = Node()
        self.lock = threading.Lock()
        self.poses = {}
        self.sim_t = None                        # 마지막 자세 메시지의 시뮬레이션 시각(s)
        self.node.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self._on_poses)

    def _on_poses(self, msg):
        got = {}
        for p in msg.pose:                       # 모델이 먼저 오고, 링크 이름은 겹칠 수 있다
            if p.name in MODELS and p.name not in got:
                q = p.orientation
                got[p.name] = {'x': p.position.x, 'y': p.position.y, 'z': p.position.z,
                               'yaw': math.atan2(2 * (q.w * q.z + q.x * q.y),
                                                 1 - 2 * (q.y * q.y + q.z * q.z)),
                               'tilt_deg': math.degrees(math.acos(max(-1.0, min(
                                   1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))}
        with self.lock:
            self.poses.update(got)
            self.sim_t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9

    def get(self, wait=0.3):
        time.sleep(wait)
        with self.lock:
            return {k: dict(v) for k, v in self.poses.items()}

    def set_pose(self, name, x, y, z, yaw=0.0):
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, rep = self.node.request(f'/world/{WORLD}/set_pose', req, Pose, Boolean, 3000)
        return bool(ok and rep.data)
