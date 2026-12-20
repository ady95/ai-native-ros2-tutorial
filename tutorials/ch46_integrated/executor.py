"""46장 실행기: 검증을 통과한 계획을 두 로봇으로 실행한다.

계획을 받을 때 검증했더라도, 단계마다 '지금 실제 상태'로 전제 조건을 다시 확인한다(39장과 같음).
- load 전: 안전 감시가 정상인가, 이동 로봇이 상하차 위치에 서 있는가, 상자가 지금도 보이는가
- drive 전: 팔이 준비 자세로 돌아갔는가
상태(state)는 계획기에 주는 것과 같은 모양이다: 천장 카메라로 찾은 상자, 이동 로봇 위치, 적재판 내용.
"""
import math
import os
import sys
import time

from cell import ARM_AREA, DECK_Z, DOCK, TRAY_X, ZONES, in_zone, inside, slot_world
from robots import ArmSide, MobileSide

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                'ch45_vision_arm'))
from arm import OBSERVE  # noqa: E402
from pick_place_check import READY  # noqa: E402

DOCK_TOL, DOCK_YAW_TOL = 0.10, 0.15


def slot_world_center(pose):
    """로봇 자세 (x, y, yaw)에서 적재판 중심의 월드 좌표."""
    x, y, yaw = pose
    return x + TRAY_X * math.cos(yaw), y + TRAY_X * math.sin(yaw)


class Cell:
    def __init__(self, weights):
        import rclpy
        if not rclpy.ok():
            rclpy.init(domain_id=46)
        from poc2 import Detector                        # 45장 YOLO 검출기(천장 카메라)
        self.arm, self.mob = ArmSide(), MobileSide(47)
        self.det = Detector(weights)
        self.tray = {'0': None, '1': None}
        self.boxes, self.ignored = [], []

    def wait_ready(self):
        ok = self.arm.wait_ready() is not None and self.mob.wait_ready()
        self.arm.add_cup()
        return ok

    # ---------- 상태 ----------
    def observe(self):
        """팔을 카메라 시야 밖으로 치우고 작업대 바닥의 상자를 찾는다.

        천장 카메라 가장자리에 상하차 위치(노란 표시, 이동 로봇)가 걸친다. 45장 YOLO는 그 장면을 본 적이 없어
        초록 상자로 잘못 잡은 적이 있다. 그래서 로봇팔 작업 영역 밖의 검출은 버린다.
        """
        self.arm.move_joints(OBSERVE)
        objs = self.det.detect(self.arm, self.arm.fresh_image())
        self.boxes = [{'color': o['label'].replace('_box', ''), 'x': o['x'], 'y': o['y']}
                      for o in objs if inside((o['x'], o['y']), ARM_AREA)]
        self.ignored = [o for o in objs if not inside((o['x'], o['y']), ARM_AREA)]
        return self.boxes

    def where(self):
        p = self.mob.pose()
        if p is None:
            return 'unknown'
        if math.dist(p[:2], DOCK[:2]) < DOCK_TOL:
            return 'dock'
        for z in ZONES:
            if in_zone(p[:2], z):
                return z
        return 'elsewhere'

    def state(self):
        return {'boxes_on_table': [{'color': b['color'], 'x': round(b['x'], 3),
                                    'y': round(b['y'], 3)} for b in self.boxes],
                'mobile_robot': {'at': self.where(), 'tray': dict(self.tray)},
                'zones': {'A': 'delivery', 'B': 'delivery', 'C': 'people work area: no entry'}}

    # ---------- 실행 ----------
    def run(self, plan, log):
        results = []
        for s in plan['steps']:
            t0 = time.monotonic()
            if self.arm.guard_state != 'OK':
                r = {'ok': False, 'error': f'safety guard: {self.arm.guard_state}'}
            elif s['skill'] == 'load':
                r = self.load(s['color'], s['slot'], log)
            else:
                r = self.drive(s['to'])
            r.update(step=s, wall_s=round(time.monotonic() - t0, 1))
            results.append(r)
            if not r['ok']:
                break
        return results

    def load(self, color, slot, log):
        p = self.mob.pose()
        if p is None or math.dist(p[:2], DOCK[:2]) > DOCK_TOL or \
                abs(math.remainder(p[2] - DOCK[2], math.tau)) > DOCK_YAW_TOL:
            return {'ok': False, 'error': f'mobile robot is not at dock: {p}'}
        if self.tray[str(slot)]:
            return {'ok': False, 'error': f'slot {slot} is not empty'}
        hits = [b for b in self.observe() if b['color'] == color]
        if not hits:
            return {'ok': False, 'error': f'no {color} box seen'}
        self.arm.mobile_obstacle(p)
        held = self.arm.pick(hits[0]['x'], hits[0]['y'], log)
        if held != f'box_{color}':
            self.arm.suction(False)
            self.arm.drop_held()
            self.arm.move_joints(READY)
            return {'ok': False, 'error': f'picked {held or "nothing"} instead of {color}'}
        # 놓을 자리: 로봇 위치 추정(AMCL)으로 적재판 중심을 어림한 뒤, 손목 카메라로 실제 중심을 찾는다
        p = self.mob.pose()
        guess = slot_world_center(p)
        seen = self.arm.find_tray(guess, log)
        if seen is None:
            self.arm.move_joints(READY)
            return {'ok': False, 'error': 'tray not found by wrist camera (box still held)'}
        if math.dist(seen, guess) > 0.15:
            self.arm.move_joints(READY)
            return {'ok': False, 'error': f'tray {math.dist(seen, guess):.2f} m from estimate'}
        shifted = (p[0] + seen[0] - guess[0], p[1] + seen[1] - guess[1], p[2])
        self.arm.mobile_obstacle(shifted)
        ok = self.arm.place_at(slot_world(slot, shifted), DECK_Z, log)
        if ok:
            self.tray[str(slot)] = color
        return {'ok': ok, 'error': '' if ok else 'place on tray failed'}

    def drive(self, to):
        code, _ = self.arm.move_joints(READY)          # 팔을 로봇 위에서 치운 뒤 출발
        if code != 1:
            return {'ok': False, 'error': 'arm could not return to ready'}
        self.arm.mobile_obstacle(None, add=False)
        ok, dt = self.mob.go_dock() if to == 'dock' else self.mob.go_zone(to)
        return {'ok': ok, 'error': '' if ok else f'navigation to {to} failed', 'nav_s': dt}

    def close(self):
        import rclpy
        self.mob.close()
        self.arm.destroy_node()
        rclpy.try_shutdown()


def report(plan, results):
    """실행 결과로 사용자에게 줄 보고문을 만든다. 모델의 reply가 아니라 실제 결과를 쓴다."""
    if not plan['steps']:
        return '실행하지 않음: ' + str(plan.get('reply', ''))
    lines = []
    for r in results:
        s = r['step']
        what = (f"{s['color']} 상자를 슬롯 {s['slot']}에 싣기" if s['skill'] == 'load'
                else f"{s['to']}(으)로 이동")
        lines.append(f"{what}: {'완료' if r['ok'] else '실패 — ' + r['error']}")
    left = len(plan['steps']) - len(results)
    if left:
        lines.append(f'남은 {left}단계는 실행하지 않음')
    return '\n'.join(lines)
