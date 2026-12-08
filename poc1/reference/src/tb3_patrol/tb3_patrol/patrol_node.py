"""Nav2로 지점들을 차례로 순찰하고 상태와 정면 최소 거리를 발행한다."""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

from tb3_patrol.scan_utils import min_front_range


def make_pose(nav, x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class RangeNode(Node):
    """/scan → /patrol/min_front_range. BasicNavigator가 기다리는 동안에도 끊기지 않게 따로 돈다."""

    def __init__(self):
        super().__init__('patrol_range')
        self.pub = self.create_publisher(Float32, '/patrol/min_front_range', 10)
        # LiDAR는 BEST_EFFORT로 발행되므로 sensor_data QoS로 받아야 한다
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        r = min_front_range(msg.ranges, msg.angle_min, msg.angle_increment,
                            msg.range_min, msg.range_max)
        self.pub.publish(Float32(data=float(r)))


class PatrolNode(BasicNavigator):
    def __init__(self):
        super().__init__(node_name='patrol_node')
        self.declare_parameter('waypoints', [0.0, 0.0])
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0])
        self.declare_parameter('loops', 1)
        status_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/patrol/status', status_qos)

    # BasicNavigator는 self.status에 목표 상태를 저장하므로 메서드 이름을 status로 지으면 덮어써진다
    def publish_status(self, text):
        self.info(f'status: {text}')
        self.status_pub.publish(String(data=text))

    def wait_nav2_with_initial_pose(self, pose, resend_s=2.0):
        """waitUntilNav2Active(localizer='amcl') 대신 쓴다.

        BasicNavigator의 초기 위치 대기 루프는 spin_once(timeout_sec=1.0)마다 초기 위치를 다시 보낸다.
        use_sim_time이 켜져 있으면 /clock(1 kHz) 때문에 spin_once가 곧바로 돌아와 초기 위치가
        수 ms마다 다시 발행되고, AMCL은 매번 필터를 초기화해 amcl_pose를 끝내 내지 않는다.
        """
        self._waitForNodeToActivate('amcl')
        self.setInitialPose(pose)
        last = time.monotonic()
        while not self.initial_pose_received:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - last > resend_s:
                self._setInitialPose()
                last = time.monotonic()
        self._waitForNodeToActivate('bt_navigator')

    def run(self):
        wp = list(self.get_parameter('waypoints').value)
        points = list(zip(wp[0::2], wp[1::2]))
        x, y, yaw = self.get_parameter('initial_pose').value
        loops = int(self.get_parameter('loops').value)

        self.wait_nav2_with_initial_pose(make_pose(self, x, y, yaw))
        for _ in range(loops):
            for i, (gx, gy) in enumerate(points):
                self.publish_status(f'NAVIGATING {i}')
                self.goToPose(make_pose(self, gx, gy))
                while not self.isTaskComplete():
                    pass  # isTaskComplete가 내부에서 spin한다
                ok = self.getResult() == TaskResult.SUCCEEDED
                self.publish_status(f'{"REACHED" if ok else "FAILED"} {i}')
        self.publish_status('FINISHED')


def main():
    rclpy.init()
    rng = RangeNode()
    ex = SingleThreadedExecutor()
    ex.add_node(rng)
    threading.Thread(target=ex.spin, daemon=True).start()
    node = PatrolNode()
    try:
        node.run()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown()
        rng.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
