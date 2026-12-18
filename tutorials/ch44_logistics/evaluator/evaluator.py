#!/usr/bin/env python3
"""44장 평가기: 집하 지점에 물품을 하나씩 놓고, 로봇이 실제로 어느 구역에 멈췄는지 Gazebo에서 직접 본다.

- 로봇 위치: Gazebo의 /world/default/pose/info(ROS 브리지를 거치지 않음, 42-2 원칙 2)
- 물품: 평가기가 Gazebo 서비스로 놓고 치운다. 로봇에게는 번호만 알린다(/pickup/arrival)
- 보고: /logistics/status (READY, PICKED, DELIVERED, DONE, FAILED)

사용법: python3 evaluator.py <시나리오.yaml> <결과.json>
"""
import json
import math
import os
import sys
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from cv_bridge import CvBridge
import cv2
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
import yaml

FUEL = 'https://fuel.gazebosim.org/1.0'
ITEMS = {  # 시나리오 이름: (정답 종류, Fuel 모델, 방향(rad))
    'suitcase1': ('suitcase', f'{FUEL}/OpenRobotics/models/Suitcase1', 1.57),
    'suitcase2': ('suitcase', f'{FUEL}/OpenRobotics/models/Suitcase2', 1.57),
    'backpack': ('backpack', f'{FUEL}/nate/models/Backpack', 3.14),
    'teddy': ('teddy_bear',
              f'{FUEL}/GoogleResearch/models/Lovable_Huggable_Cuddly_Boutique_Teddy_Bear_Beige', 3.14),
    'box': ('other', f'{FUEL}/kjsRobotics/models/Cardboard box', 0.0),
    'bottle': ('other', f'{FUEL}/iche033/models/Water Bottle', 0.0),
}
ZONE_OF = {'suitcase': 'A', 'backpack': 'B', 'teddy_bear': 'C', 'other': 'R'}
PLACES = {'P': (-2.0, -0.5), 'A': (1.8, -0.45), 'B': (0.5, 1.7), 'C': (-1.0, 1.6), 'R': (0.5, -1.7)}
ITEM_XY = (-1.3, -0.5)           # P 정면 0.7 m
ROBOT = 'waffle_pi'


class Evaluator(Node):
    def __init__(self):
        super().__init__('logistics_evaluator')
        self.arrival = self.create_publisher(String, '/pickup/arrival', 10)
        latched = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.reports = []
        self.create_subscription(String, '/logistics/status',
                                 lambda m: self.reports.append((self.sim, m.data)), latched)
        self.image = None                    # 실패 분석용 증거(판정에는 쓰지 않는다)
        self.create_subscription(Image, '/camera/image_raw',
                                 lambda m: setattr(self, 'image', m), qos_profile_sensor_data)
        self.sim = 0.0                       # Gazebo 시뮬레이션 시각(pose/info 헤더)
        self.track = []                      # (sim, x, y, 방향(rad))
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/default/pose/info', self.on_pose)

    def on_pose(self, msg):                  # gz 스레드에서 불린다
        for p in msg.pose:
            if p.name == ROBOT:
                t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                if not self.track or t - self.track[-1][0] >= 0.1:
                    self.track.append((t, p.position.x, p.position.y, yaw))
                self.sim = t
                return

    # ---- Gazebo 물품 조작 ----
    def spawn(self, name, uri, yaw):
        req = EntityFactory()
        req.sdf = (f'<sdf version="1.6"><include><name>{name}</name><uri>{uri}</uri>'
                   f'<pose>{ITEM_XY[0]} {ITEM_XY[1]} 0 0 0 {yaw}</pose></include></sdf>')
        ok, rep = self.gz.request('/world/default/create', req, EntityFactory, Boolean, 10000)
        return ok and rep.data

    def remove(self, name):
        req = Entity()
        req.name, req.type = name, Entity.MODEL
        ok, rep = self.gz.request('/world/default/remove', req, Entity, Boolean, 5000)
        return ok and rep.data

    # ---- 관찰 ----
    def spin_until(self, cond, sim_timeout):
        start = self.sim
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
            if self.sim - start > sim_timeout:
                return False
        return False

    def pos(self):
        return self.track[-1][1:3] if self.track else (math.inf, math.inf)

    def dist(self, place):
        x, y = self.pos()
        return math.hypot(x - PLACES[place][0], y - PLACES[place][1])

    def still(self, seconds=1.0):
        """최근 seconds(시뮬레이션 시각) 동안 5 cm·3도 넘게 움직이거나 돌지 않았는가."""
        if not self.track or self.track[-1][0] - self.track[0][0] < seconds:
            return False
        recent = [p for p in self.track if p[0] >= self.track[-1][0] - seconds]
        _, x0, y0, a0 = recent[0]
        return all(math.hypot(x - x0, y - y0) < 0.05
                   and abs(math.atan2(math.sin(a - a0), math.cos(a - a0))) < math.radians(3)
                   for _, x, y, a in recent)

    def stops_between(self, t0, t1):
        """t0~t1 사이에 1.5초 넘게 멈춘 구역 목록(순서대로, 중복 제거). 요구사항은 2초 하역."""
        zones, seg = [], [p for p in self.track if t0 <= p[0] <= t1]
        for i, (t, x, y, _) in enumerate(seg):
            for z in 'ABCR':
                if math.hypot(x - PLACES[z][0], y - PLACES[z][1]) > 0.4:
                    continue
                # 이 점부터 5 cm 안에 머문 연속 구간의 길이를 잰다
                end = t
                for qt, qx, qy, _ in seg[i:]:
                    if math.hypot(qx - x, qy - y) >= 0.05:
                        break
                    end = qt
                if end - t >= 1.5 and (not zones or zones[-1] != z):
                    zones.append(z)
        return zones


def main():
    scenario = yaml.safe_load(open(sys.argv[1]))
    out_path = sys.argv[2]
    rclpy.init()
    ev = Evaluator()
    result = {'scenario': scenario['name'], 'parcels': [], 'checks': {}}
    t_wall = time.monotonic()

    ok = ev.spin_until(lambda: any(r == 'READY' for _, r in ev.reports), scenario.get('ready_timeout', 180))
    result['checks']['ready'] = ok
    t_start = ev.sim
    for k, key in enumerate(scenario['items'] if ok else [], 1):
        kind, uri, yaw = ITEMS[key]
        parcel, model = f'parcel_{k}', f'item_{k}'
        entry = {'parcel': parcel, 'item': key, 'expected_kind': kind, 'expected_zone': ZONE_OF[kind]}
        # 로봇이 P에 멈춰 있을 때 물품을 놓는다
        if not ev.spin_until(lambda: ev.dist('P') < 0.35 and ev.still(2.0), 200):
            entry['error'] = 'robot not at P'
            result['parcels'].append(entry)
            break
        # 놓는 순간의 로봇 자세와, 로봇 정면에서 본 물품 방향(실패 분석용)
        x, y = ev.pos()
        yaw_now = ev.track[-1][3]
        bearing = math.atan2(ITEM_XY[1] - y, ITEM_XY[0] - x) - yaw_now
        entry['pickup_pose'] = [round(x, 2), round(y, 2), round(math.degrees(yaw_now), 1)]
        entry['item_bearing_deg'] = round(math.degrees(math.atan2(math.sin(bearing), math.cos(bearing))), 1)
        ev.spawn(model, uri, yaw)
        ev.spin_until(lambda: False, 2.0)
        if ev.image is not None:             # 로봇이 본 장면을 남긴다(실패 분석용)
            cv2.imwrite(os.path.join(os.path.dirname(out_path), f'{parcel}.png'),
                        CvBridge().imgmsg_to_cv2(ev.image, 'bgr8'))
        ev.arrival.publish(String(data=parcel))
        t0 = ev.sim
        # P를 떠나면 실린 것으로 보고 물품을 치운다
        left = ev.spin_until(lambda: ev.dist('P') > 0.5, 120)
        ev.remove(model)
        if not left:
            entry['error'] = 'robot did not leave P'
            result['parcels'].append(entry)
            continue
        back = ev.spin_until(lambda: ev.dist('P') < 0.35 and ev.still(2.0), 240)
        t1 = ev.sim
        stops = ev.stops_between(t0, t1)
        reports = [r for _, r in ev.reports if parcel in r.split()]
        picked = next((r.split()[2] for r in reports if r.startswith('PICKED')), None)
        delivered = next((r.split()[2] for r in reports if r.startswith('DELIVERED')), None)
        entry.update({'stops': stops, 'returned': back, 'reported_kind': picked,
                      'reported_zone': delivered, 'sim_s': round(t1 - t0, 1)})
        entry['ok'] = (back and bool(stops) and stops[0] == ZONE_OF[kind]
                       and picked == kind and delivered == ZONE_OF[kind])
        result['parcels'].append(entry)
        if not back:
            break
    ev.arrival.publish(String(data='END'))
    done = ev.spin_until(lambda: any(r == 'DONE' for _, r in ev.reports), 30)
    result['checks'].update({
        'all_parcels_ok': ok and len(result['parcels']) == len(scenario['items'])
        and all(p.get('ok') for p in result['parcels']),
        'done_reported': done,
        'within_time': ev.sim - t_start <= scenario.get('time_limit', 600),
    })
    result['sim_total_s'] = round(ev.sim - t_start, 1)
    result['wall_s'] = round(time.monotonic() - t_wall, 1)
    result['reports'] = [(round(t - t_start, 1), r) for t, r in ev.reports]
    result['track'] = [(round(t - t_start, 1), round(x, 2), round(y, 2)) for t, x, y, _ in ev.track[::5]]
    result['passed'] = all(result['checks'].values())
    json.dump(result, open(out_path, 'w'), ensure_ascii=False, indent=1)
    print(json.dumps({k: result[k] for k in ('scenario', 'checks', 'passed', 'sim_total_s')},
                     ensure_ascii=False))
    for p in result['parcels']:
        print(json.dumps(p, ensure_ascii=False))
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
