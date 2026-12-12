"""전방 장애물 감시 노드."""
from obstacle_monitor.geometry import front_min_distance
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


class ObstacleMonitor(Node):

    def __init__(self):
        super().__init__('obstacle_monitor')
        self.declare_parameter('warn_distance', 0.5)
        self.declare_parameter('front_angle_deg', 60.0)
        self.dist_pub = self.create_publisher(Float32, '/obstacle/min_distance', 10)
        self.warn_pub = self.create_publisher(Bool, '/obstacle/warning', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        d = front_min_distance(scan.ranges, scan.angle_min, scan.angle_increment,
                               scan.range_min, scan.range_max,
                               self.get_parameter('front_angle_deg').value)
        self.dist_pub.publish(Float32(data=float(d)))
        warn = d < self.get_parameter('warn_distance').value
        self.warn_pub.publish(Bool(data=bool(warn)))


def main():
    rclpy.init()
    node = ObstacleMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
