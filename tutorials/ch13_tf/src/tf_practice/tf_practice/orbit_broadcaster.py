"""부모 좌표계 둘레를 원을 그리며 도는 좌표계(orbit_target)를 TF로 발행한다.

ros2 run tf_practice orbit_broadcaster --ros-args -p parent_frame:=odom -p radius:=1.0
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from tf_practice.geometry import orbit_pose, yaw_to_quaternion


class OrbitBroadcaster(Node):
    def __init__(self):
        super().__init__('orbit_broadcaster')
        self.parent = self.declare_parameter('parent_frame', 'odom').value
        self.child = self.declare_parameter('child_frame', 'orbit_target').value
        self.radius = self.declare_parameter('radius', 1.0).value
        self.omega = self.declare_parameter('omega', 0.5).value
        self.broadcaster = TransformBroadcaster(self)
        self.t0 = self.get_clock().now()
        self.create_timer(0.05, self.publish)  # 20 Hz

    def publish(self):
        now = self.get_clock().now()
        t = (now - self.t0).nanoseconds / 1e9
        x, y, yaw = orbit_pose(t, self.radius, self.omega)
        msg = TransformStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.parent
        msg.child_frame_id = self.child
        msg.transform.translation.x = x
        msg.transform.translation.y = y
        q = yaw_to_quaternion(yaw)
        (msg.transform.rotation.x, msg.transform.rotation.y,
         msg.transform.rotation.z, msg.transform.rotation.w) = q
        self.broadcaster.sendTransform(msg)


def main():
    rclpy.init()
    node = OrbitBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
