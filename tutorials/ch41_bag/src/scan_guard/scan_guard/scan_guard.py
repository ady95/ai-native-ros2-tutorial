"""LiDAR 전처리 노드: /scan_in → /scan_guarded.

Nav2(AMCL, 코스트맵)는 이 노드가 낸 /scan_guarded만 본다.
- 거리값 정리는 guard.clean_ranges
- 헤더(시각, frame_id)는 원본을 그대로 유지한다. 시각을 새로 찍으면 TF와 어긋난다
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from scan_guard.guard import clean_ranges
from sensor_msgs.msg import LaserScan


class ScanGuard(Node):

    def __init__(self):
        super().__init__('scan_guard')
        self.max_range = self.declare_parameter('max_range', 3.5).value
        self.pub = self.create_publisher(LaserScan, 'scan_guarded', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan_in', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max = msg.angle_min, msg.angle_max
        out.angle_increment, out.time_increment = msg.angle_increment, msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.ranges = clean_ranges(msg.ranges, msg.range_min, self.max_range)
        out.intensities = msg.intensities
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ScanGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
