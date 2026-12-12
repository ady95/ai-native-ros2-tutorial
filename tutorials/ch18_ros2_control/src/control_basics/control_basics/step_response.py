"""차동 구동 제어기 계단 응답 측정 (04장 점검용 로봇 env_check_bot).

1 s 정지 → v 명령을 hold초 동안 50 Hz로 발행 → 발행을 끊는다(cmd_vel_timeout 확인).
/diff_drive_controller/odom의 선속도를 시뮬레이션 시간 기준으로 기록해 JSON으로 출력한다.
"""
import json

from control_basics.step_metrics import step_metrics
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


class StepResponse(Node):
    def __init__(self):
        super().__init__('step_response')
        self.declare_parameter('v', 0.3)
        self.declare_parameter('hold', 3.0)
        self.v = self.get_parameter('v').value
        self.hold = self.get_parameter('hold').value
        self.pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_odom, 50)
        self.create_timer(0.02, self.on_timer)
        self.t0 = None
        self.samples = []
        self.done = False

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        if self.t0 is None:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((stamp - self.t0, msg.twist.twist.linear.x))

    def on_timer(self):
        if self.t0 is None:
            if self.now_s() > 0.0:      # /clock을 받기 시작하면 측정 시작(제어기가 꺼져 있어도 진행)
                self.t0 = self.now_s()
            return
        t = self.now_s() - self.t0
        if 1.0 <= t < 1.0 + self.hold:
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.twist.linear.x = self.v
            self.pub.publish(cmd)
        elif t >= 1.0 + self.hold + 2.0:
            self.done = True


def main():
    rclpy.init()
    node = StepResponse()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    m = step_metrics(node.samples, 1.0, 1.0 + node.hold, node.v)
    m['steady_value'] = round(m['steady_value'], 4) if m['steady_value'] is not None else None
    m['odom_samples'] = len(node.samples)
    print(json.dumps(m, ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
