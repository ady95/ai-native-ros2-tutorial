#!/usr/bin/env python3
"""개발용: 집하 지점(P 정면 0.7 m)에 시험 물품을 놓고 /pickup/arrival로 알린다.

사용법 (ROS 2 환경에서):
  python3 tools/place_item.py suitcase parcel_1   # 놓고 도착 알림
  python3 tools/place_item.py clear               # 놓은 물품 치우기
  python3 tools/place_item.py end                 # END 알림
물품: suitcase, backpack, teddy_bear, box(other)
"""
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import String

FUEL = 'https://fuel.gazebosim.org/1.0'
MODELS = {
    'suitcase': (f'{FUEL}/OpenRobotics/models/Suitcase1', 1.57),
    'backpack': (f'{FUEL}/nate/models/Backpack', 3.14),
    'teddy_bear': (f'{FUEL}/GoogleResearch/models/Lovable_Huggable_Cuddly_Boutique_Teddy_Bear_Beige', 3.14),
    'box': (f'{FUEL}/kjsRobotics/models/Cardboard box', 0.0),
}


def gz(service, reqtype, req):
    subprocess.run(['gz', 'service', '-s', service, '--reqtype', reqtype, '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '10000', '--req', req], check=False, capture_output=True)


def announce(text):
    rclpy.init()
    n = rclpy.create_node('place_item')
    pub = n.create_publisher(String, '/pickup/arrival', 10)
    end = time.monotonic() + 10.0  # 구독자(임무 노드)와 연결될 때까지 기다린다
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        time.sleep(0.1)
    time.sleep(0.5)                # 연결 직후 첫 메시지 유실 방지
    pub.publish(String(data=text))
    time.sleep(0.5)
    rclpy.shutdown()


def main():
    what = sys.argv[1]
    if what == 'clear':
        gz('/world/default/remove', 'gz.msgs.Entity', "name: 'dev_item' type: MODEL")
    elif what == 'end':
        announce('END')
    else:
        uri, yaw = MODELS[what]
        gz('/world/default/remove', 'gz.msgs.Entity', "name: 'dev_item' type: MODEL")
        gz('/world/default/create', 'gz.msgs.EntityFactory',
           f"sdf: '<sdf version=\"1.6\"><include><name>dev_item</name><uri>{uri}</uri>"
           f"<pose>-1.3 -0.5 0 0 0 {yaw}</pose></include></sdf>'")
        time.sleep(2.0)
        announce(sys.argv[2] if len(sys.argv) > 2 else 'parcel_1')


if __name__ == '__main__':
    main()
