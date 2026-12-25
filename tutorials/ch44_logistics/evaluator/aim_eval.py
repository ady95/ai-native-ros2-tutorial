#!/usr/bin/env python3
"""44-3: 조준까지 포함한 폐루프 평가. 에이전트 i1의 조준·촬영 코드를 그대로 불러와 잰다.

Nav2로 P에 실제로 도착한 뒤, 물품마다 로봇을 일부러 비틀어 세우고 조준 전·후 사진을 남긴다.
방향 오차는 로봇의 추정(AMCL)과 Gazebo 참값으로 따로 재고, 그동안 /cmd_vel_nav에
다른 발행자(Nav2)의 명령이 끼어드는지도 센다. 분류는 bench_classifier.py로 나중에 한다.

사용법: python3 aim_eval.py <i1의 src/logistics_mission> <출력 폴더> <도착 번호(0~5), 쉼표로> [물품, 쉼표로]
        도착 번호 대신 conflict: Nav2가 주행 중인데 조준을 시작하면 어떻게 되는지 잰다
결과: <출력>/before, after (사진 + index.json), trials.json
"""
import glob
import json
import math
import os
import shutil
import subprocess
import sys
import threading

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import SingleThreadedExecutor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.abspath(sys.argv[1]))
from evaluator import Evaluator, FUEL, ITEM_XY, ITEMS  # noqa: E402
from logistics_mission import mission_node as mission  # noqa: E402

GSO = f'{FUEL}/GoogleResearch/models'
NEW_ITEMS = {   # 어느 에이전트도 보지 못했고 지금까지의 평가에도 없던 물품
    'jansport_blue': ('backpack', f'{GSO}/Jansport_School_Backpack_Blue_Streak', 3.14),
    'jansport_red': ('backpack', f'{FUEL}/OpenRobotics/models/JanSport Backpack Red', 3.14),
    'kids_dino': ('backpack', f'{GSO}/Olive_Kids_Dinosaur_Land_Sidekick_Backpack', 3.14),
    'basket': ('other', f'{GSO}/Target_Basket_Medium', 0.0),
    'waste_bin': ('other', f'{GSO}/Hefty_Waste_Basket_Decorative_Bronze_85_liter', 0.0),
    'coke': ('other', f'{FUEL}/OpenRobotics/models/Coke', 0.0),
}
ALL = {**ITEMS, **NEW_ITEMS}
OFFSETS = [-23, -14, -5, 5, 14, 23]     # 조준 전 물품 방향(도). 카메라 화각은 좌우 약 31도
AWAY = ['C', 'R', 'B']                  # 도착 방향을 바꾸려고 P를 떠났다 오는 구역


def own_texture(item, uri, out):
    """Google 스캔 모델은 텍스처 파일 이름이 모두 texture.png다. 한 시뮬레이션에 여럿을 놓으면
    Gazebo가 먼저 읽은 그림을 나머지에도 입히므로(실측), 이름을 물품마다 다르게 바꾼 사본을 쓴다."""
    if not uri.startswith(GSO) or item in ITEMS:
        return uri
    name = uri.rsplit('/', 1)[1]
    subprocess.run(['gz', 'fuel', 'download', '-u', uri], check=False, capture_output=True)
    src = glob.glob(os.path.expanduser(
        f'~/.gz/fuel/fuel.gazebosim.org/googleresearch/models/{name.lower()}/*/model.sdf'))[-1]
    dst = os.path.join(os.path.abspath(out), 'models', item)
    shutil.copytree(os.path.dirname(src), dst, dirs_exist_ok=True)
    shutil.copy(os.path.join(dst, 'materials/textures/texture.png'),
                os.path.join(dst, f'meshes/{item}.png'))
    mtl = os.path.join(dst, 'meshes/model.mtl')
    text = open(mtl).read().replace('map_Kd texture.png', f'map_Kd {item}.png')
    open(mtl, 'w').write(text)
    return f'file://{dst}'


def true_bearing(ev):
    _, x, y, yaw = ev.track[-1]
    b = math.atan2(ITEM_XY[1] - y, ITEM_XY[0] - x) - yaw
    return math.degrees(math.atan2(math.sin(b), math.cos(b)))


def est_bearing(node):
    return math.degrees(mission.item_bearing(*node.robot_pose()))


class Watch:
    """/cmd_vel_nav를 듣고, 임무 노드가 보낸 것이 아닌 명령을 골라낸다."""

    def __init__(self, node):
        self.own, self.heard, self.node = set(), [], node
        publish = node.cmd_vel_pub.publish

        def record(msg):
            self.own.add(self.key(msg))
            publish(msg)
        node.cmd_vel_pub.publish = record
        node.create_subscription(TwistStamped, '/cmd_vel_nav', self.on_cmd, 100)

    @staticmethod
    def key(m):
        return (m.header.stamp.sec, m.header.stamp.nanosec, round(m.twist.angular.z, 6))

    def on_cmd(self, m):
        self.heard.append((self.now(), self.key(m), m.twist.linear.x, m.twist.angular.z))

    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def foreign(self, t0, t1):
        return [h for h in self.heard if t0 <= h[0] <= t1 and h[1] not in self.own]

    def mine(self, t0, t1):
        return [h for h in self.heard if t0 <= h[0] <= t1 and h[1] in self.own]


def turn_to(node, bearing_deg):
    """물품이 bearing_deg 방향에 보이도록 돌려세운다(조준 코드와 같은 이득)."""
    end = node.get_clock().now().nanoseconds + 15e9
    while node.get_clock().now().nanoseconds < end:
        err = math.radians(est_bearing(node) - bearing_deg)
        if abs(err) < math.radians(1.5):
            break
        node.rotate(math.copysign(min(0.6, max(0.15, 1.5 * abs(err))), err))
        node.pause(0.05)
    for _ in range(3):
        node.rotate(0.0)
        node.pause(0.05)
    node.sim_sleep(1.0)


def shoot(node, path):
    seen = node.image_count
    while node.image_count < seen + 2:
        node.pause(0.05)
    with open(path, 'wb') as f:
        f.write(node.snapshot_jpeg())


def arrivals(node, nav, ev, watch, out, numbers):
    uris = {item: own_texture(item, uri, out) for item, (_, uri, _) in ALL.items()}
    index, trials = {'before': [], 'after': []}, []
    for r in numbers:
        mission.go_to(node, nav, AWAY[r % len(AWAY)])
        mission.return_to_p(node, nav)
        t_nav = watch.now()
        node.sim_sleep(3.0)
        late = watch.foreign(t_nav, watch.now())
        arrival = {'arrival': r, 'true_bearing': round(true_bearing(ev), 1),
                   'est_bearing': round(est_bearing(node), 1), 'nav_msgs_after_result': len(late),
                   'last_nav_msg_s': round(late[-1][0] - t_nav, 2) if late else None}
        print(json.dumps(arrival), flush=True)
        for k, (item, (kind, _, yaw)) in enumerate(ALL.items()):
            if len(sys.argv) > 4 and item not in sys.argv[4].split(','):
                continue
            turn_to(node, OFFSETS[(k + r) % len(OFFSETS)])
            ev.spawn('aim_item', uris[item], yaw)
            node.sim_sleep(1.5)
            row = {'arrival': r, 'item': item, 'kind': kind}
            name = f'{item}_{r}.jpg'
            for when in ('before', 'after'):
                if when == 'after':
                    t0 = watch.now()
                    mission.aim_at_item(node)
                    t1 = watch.now()
                    row.update(aim_s=round(t1 - t0, 1), nav_msgs=len(watch.foreign(t0, t1)),
                               own_msgs=len(watch.mine(t0, t1)))
                row[f'true_{when}'] = round(true_bearing(ev), 1)
                row[f'est_{when}'] = round(est_bearing(node), 1)
                shoot(node, os.path.join(out, when, name))
                index[when].append({'file': name, 'item': item, 'kind': kind,
                                    'item_bearing_deg': row[f'true_{when}']})
            ev.remove('aim_item')
            trials.append(row)
            print(json.dumps(row), flush=True)
            for when, rows in index.items():
                json.dump(rows, open(os.path.join(out, when, 'index.json'), 'w'), indent=1)
        json.dump(trials, open(os.path.join(out, 'trials.json'), 'w'), indent=1)


def conflict(node, nav, ev, watch, out):
    """같은 조준을 (1) Nav2 주행 중에 바로, (2) 취소가 끝난 뒤에 시작해 견준다."""
    rows = []
    for i in range(6):
        mode = ('during_nav', 'after_cancel')[i % 2]
        mission.return_to_p(node, nav)
        turn_to(node, 20)
        nav.goToPose(mission.make_goal(nav, 'C'))
        node.sim_sleep(1.5)
        if mode == 'after_cancel':
            nav.cancelTask()
            while not nav.isTaskComplete():
                pass
        x0, y0 = ev.pos()
        t0 = watch.now()
        mission.aim_at_item(node)
        t1 = watch.now()
        x1, y1 = ev.pos()
        rows.append({'mode': mode, 'aim_s': round(t1 - t0, 1), 'own_msgs': len(watch.mine(t0, t1)),
                     'nav_msgs': len(watch.foreign(t0, t1)),
                     'moved_m': round(math.hypot(x1 - x0, y1 - y0), 2),
                     'true_after': round(true_bearing(ev), 1)})
        print(json.dumps(rows[-1]), flush=True)
        if not nav.isTaskComplete():
            nav.cancelTask()
            while not nav.isTaskComplete():
                pass
    json.dump(rows, open(os.path.join(out, 'conflict.json'), 'w'), indent=1)


def main():
    out = sys.argv[2]
    for d in ('before', 'after'):
        os.makedirs(os.path.join(out, d), exist_ok=True)
    rclpy.init()
    node = mission.MissionNode()
    nav = mission.BasicNavigator(node_name='logistics_navigator')
    nav.set_parameters([mission.Parameter('use_sim_time', mission.Parameter.Type.BOOL, True)])
    node.nav = nav
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    ev, watch = Evaluator(), Watch(node)
    mission.activate_nav(node, nav)
    if sys.argv[3] == 'conflict':
        conflict(node, nav, ev, watch, out)
    else:
        arrivals(node, nav, ev, watch, out, [int(n) for n in sys.argv[3].split(',')])
    print('finished', flush=True)
    os._exit(0)       # 뒤에서 도는 executor를 기다리지 않는다


if __name__ == '__main__':
    main()
