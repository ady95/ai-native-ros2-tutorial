# Copyright 2026 reader
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from obstacle_monitor.distance import front_min_distance, is_warning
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

        self._dist_pub = self.create_publisher(
            Float32, '/obstacle/min_distance', 10)
        self._warn_pub = self.create_publisher(
            Bool, '/obstacle/warning', 10)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg: LaserScan):
        warn_distance = self.get_parameter('warn_distance').value
        front_angle_deg = self.get_parameter('front_angle_deg').value

        min_dist = front_min_distance(
            msg.ranges, msg.angle_min, msg.angle_increment,
            msg.range_min, msg.range_max, front_angle_deg)

        self._dist_pub.publish(Float32(data=float(min_dist)))
        self._warn_pub.publish(Bool(data=bool(is_warning(min_dist, warn_distance))))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
