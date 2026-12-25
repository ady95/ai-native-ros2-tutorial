"""새로 뜬 구독자가 /map을 받기까지를 두 단계로 나눠 잰다(23-2).

match_s: 발행자를 발견해 연결될 때까지, map_s: 보존된 지도가 도착할 때까지(모두 구독 시작부터의 초).
사용법: ros2 run map_lab map_probe
"""
import json
import time

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.qos import DurabilityPolicy, QoSProfile


def main():
    rclpy.init()
    node = rclpy.create_node('map_probe')
    t0, seen = time.monotonic(), {}

    def mark(key):
        seen.setdefault(key, round(time.monotonic() - t0, 3))

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(
        OccupancyGrid, 'map', lambda _: mark('map_s'), latched,
        event_callbacks=SubscriptionEventCallbacks(matched=lambda _: mark('match_s')))
    while len(seen) < 2 and time.monotonic() - t0 < 15:
        rclpy.spin_once(node, timeout_sec=0.02)
    print(json.dumps(seen), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
