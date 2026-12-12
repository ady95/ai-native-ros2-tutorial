"""차동 구동 오도메트리를 직접 계산해 diff_drive_controller의 odom과 비교한다.

04장 점검용 로봇(env_check_bot)을 띄운 상태에서 실행한다.
일정한 v, w를 보내 호를 그리게 하고, 바퀴 회전각으로 자세를 적분한다.
바퀴 반지름을 2% 틀리게 넣은 계산도 함께 돌려 오차가 어떻게 쌓이는지 본다.
"""
import json
import math

from geometry_msgs.msg import TwistStamped
from kinematics_basics.diff_drive import arc_pose, body_to_wheels, WheelOdometry
from kinematics_basics.rotations import yaw_from_quat
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class OdomCheck(Node):
    def __init__(self):
        super().__init__('odom_check')
        self.declare_parameter('v', 0.2)
        self.declare_parameter('w', 0.4)
        self.declare_parameter('duration', 6.0)
        self.declare_parameter('radius', 0.05)
        self.declare_parameter('separation', 0.35)
        names = ('v', 'w', 'duration', 'radius', 'separation')
        p = {n: self.get_parameter(n).value for n in names}
        self.p = p
        self.odom_ok = WheelOdometry(p['radius'], p['separation'])
        self.odom_bad = WheelOdometry(p['radius'] * 1.02, p['separation'])
        self.ctrl = None
        self.wheel_vel = []
        self.start = None
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_odom, 10)
        self.create_timer(0.02, self.on_timer)
        self.done = False

    def on_joints(self, msg):
        try:
            i_l = msg.name.index('left_wheel_joint')
            i_r = msg.name.index('right_wheel_joint')
        except ValueError:
            return
        self.odom_ok.update(msg.position[i_l], msg.position[i_r])
        self.odom_bad.update(msg.position[i_l], msg.position[i_r])
        if self.start is not None and msg.velocity:
            self.wheel_vel.append((msg.velocity[i_l], msg.velocity[i_r]))

    def on_odom(self, msg):
        p = msg.pose.pose
        self.ctrl = (p.position.x, p.position.y, yaw_from_quat(
            (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)))

    def on_timer(self):
        now = self.get_clock().now()
        if self.start is None:
            if self.ctrl is None:      # 제어기가 odom을 내기 시작할 때까지 기다린다
                return
            self.start = now
        elapsed = (now - self.start).nanoseconds * 1e-9
        cmd = TwistStamped()
        cmd.header.stamp = now.to_msg()
        if elapsed < self.p['duration']:
            cmd.twist.linear.x = self.p['v']
            cmd.twist.angular.z = self.p['w']
            self.pub.publish(cmd)
        elif elapsed < self.p['duration'] + 2.0:
            self.pub.publish(cmd)      # 0 속도로 세운다
        else:
            self.done = True

    def report(self):
        p = self.p
        mid = self.wheel_vel[len(self.wheel_vel) // 2] if self.wheel_vel else (None, None)
        expect = body_to_wheels(p['v'], p['w'], p['radius'], p['separation'])
        ideal = arc_pose(p['v'], p['w'], p['duration'])

        def r(pose):
            return [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 2)]

        def dist(a, b):
            return round(math.hypot(a[0] - b[0], a[1] - b[1]), 4)
        return {
            'cmd': {'v': p['v'], 'w': p['w'], 'duration_s': p['duration']},
            'wheel_rad_s': {'expected': [round(x, 3) for x in expect],
                            'measured_mid': [round(x, 3) for x in mid] if mid[0] else None},
            'ideal_arc': r(ideal),
            'controller_odom': r(self.ctrl),
            'my_odom': r(self.odom_ok.pose()),
            'my_odom_radius_plus_2pct': r(self.odom_bad.pose()),
            'my_vs_controller_m': dist(self.odom_ok.pose(), self.ctrl),
            'radius_error_drift_m': dist(self.odom_bad.pose(), self.odom_ok.pose()),
        }


def main():
    rclpy.init()
    node = OdomCheck()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(json.dumps(node.report(), ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
