#!/usr/bin/env python3
"""흡착 판정 노드: 흡착을 켜면 컵 끝 바로 아래에 있는 상자만 붙인다.

Gazebo DetachableJoint는 attach 신호를 받으면 거리와 무관하게 상자를 손목에 묶는다.
그대로 두면 엉뚱한 곳에서 흡착을 켜도 집기에 성공하므로, 모든 제어 방식이 이 노드를 거치게 한다.

입력  /gripper/suction (std_msgs/Bool)  True=흡착 켬, False=끔
출력  /gripper/holding (std_msgs/String) 붙어 있는 상자 이름, 없으면 빈 문자열 (10 Hz)
판정  흡착이 켜져 있는 동안 20 Hz로 검사해, 컵 끝과 상자 윗면 중심의
      수평 거리 2 cm 이하, 높이 차 -0.5~1.0 cm, 상자 기울기 20도 미만이면 그 상자를 붙인다.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener

BOXES = ('box_red', 'box_green', 'box_blue')
BOX = 0.05            # 상자 한 변
CUP_LEN = 0.05        # tool0 → 컵 끝
XY_TOL = 0.02         # 컵 반지름. 이보다 멀면 컵이 윗면을 덮지 못한다
Z_LOW, Z_HIGH = -0.005, 0.010


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))


class Suction(Node):
    def __init__(self):
        super().__init__('suction', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.on, self.holding, self.poses = False, '', {}
        self.attach = {b: self.create_publisher(Empty, f'/gripper/attach/{b}', 10) for b in BOXES}
        self.detach = {b: self.create_publisher(Empty, f'/gripper/detach/{b}', 10) for b in BOXES}
        self.state_pub = self.create_publisher(String, '/gripper/holding', 10)
        for b in BOXES:
            self.create_subscription(Odometry, f'/{b}/pose',
                                     lambda m, b=b: self.poses.__setitem__(b, m.pose.pose), 10)
        self.create_subscription(Bool, '/gripper/suction', self.on_cmd, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.release_all = 20          # 시작 직후 DetachableJoint가 붙여 둔 상자를 모두 푼다
        self.create_timer(0.05, self.tick)
        self.create_timer(0.1, lambda: self.state_pub.publish(String(data=self.holding)))

    def on_cmd(self, msg):
        self.on = bool(msg.data)
        if not self.on and self.holding:
            self.detach[self.holding].publish(Empty())
            self.get_logger().info(f'release {self.holding}')
            self.holding = ''

    def tip(self):
        try:
            t = self.tf.lookup_transform('base_link', 'tool0', rclpy.time.Time()).transform
        except Exception:
            return None
        q = t.rotation
        # tool0 z축(공구 방향)의 세계 성분
        z = (2 * (q.x * q.z + q.y * q.w), 2 * (q.y * q.z - q.x * q.w), 1 - 2 * (q.x ** 2 + q.y ** 2))
        p = t.translation
        return (p.x + CUP_LEN * z[0], p.y + CUP_LEN * z[1], p.z + CUP_LEN * z[2])

    def tick(self):
        if self.release_all > 0:
            self.release_all -= 1
            for b in BOXES:
                self.detach[b].publish(Empty())
            return
        if not self.on or self.holding:
            return
        tip = self.tip()
        if tip is None:
            return
        for b, p in self.poses.items():
            top = p.position.z + BOX / 2
            dxy = math.hypot(tip[0] - p.position.x, tip[1] - p.position.y)
            dz = tip[2] - top
            if dxy <= XY_TOL and Z_LOW <= dz <= Z_HIGH and tilt_deg(p.orientation) < 20:
                self.attach[b].publish(Empty())
                self.holding = b
                self.get_logger().info(f'attach {b} (dxy {dxy * 1000:.1f} mm, dz {dz * 1000:.1f} mm)')
                return


def main():
    rclpy.init()
    rclpy.spin(Suction())


if __name__ == '__main__':
    main()
