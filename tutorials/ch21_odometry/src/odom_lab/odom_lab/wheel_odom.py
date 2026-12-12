"""/joint_states의 바퀴 회전각으로 오도메트리를 직접 계산해 /wheel_odom으로 발행한다.

wheel_radius·wheel_separation 파라미터를 일부러 틀리게 주면 보정(calibration) 오차를 재현할 수 있다.
"""
import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from odom_lab.kinematics import integrate, wheel_step


class WheelOdom(Node):
    def __init__(self):
        super().__init__('wheel_odom')
        self.radius = self.declare_parameter('wheel_radius', 0.033).value
        self.separation = self.declare_parameter('wheel_separation', 0.287).value
        self.left = self.declare_parameter('left_joint', 'wheel_left_joint').value
        self.right = self.declare_parameter('right_joint', 'wheel_right_joint').value
        self.pose = (0.0, 0.0, 0.0)
        self.last = None
        self.pub = self.create_publisher(Odometry, 'wheel_odom', 10)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 50)

    def on_joints(self, msg):
        try:
            angles = (msg.position[msg.name.index(self.left)],
                      msg.position[msg.name.index(self.right)])
        except ValueError:
            return
        if self.last is not None:
            d_left = (angles[0] - self.last[0]) * self.radius
            d_right = (angles[1] - self.last[1]) * self.radius
            ds, dth = wheel_step(d_left, d_right, self.separation)
            self.pose = integrate(self.pose, ds, dth)
        self.last = angles
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x, out.pose.pose.position.y = self.pose[0], self.pose[1]
        out.pose.pose.orientation.z = math.sin(self.pose[2] / 2)
        out.pose.pose.orientation.w = math.cos(self.pose[2] / 2)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = WheelOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001 — 종료 신호와 겹치면 RCLError(context is not valid)가 날 수 있다
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
