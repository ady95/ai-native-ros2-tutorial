"""상하차 정확도와 싣기: 구역을 돌아 D로 온 뒤 상자 두 개를 싣고, 상자가 슬롯 중심에서 얼마나 벗어났는지 참값으로 잰다.

    python3 load_check.py --repeat 3 --out results/load.jsonl
"""
import argparse
import json
import math

from cell import DOCK, ZONES, slot_world
from executor import Cell
from pipeline import WEIGHTS
from run_eval import reset
from truth import Truth


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--repeat', type=int, default=3)
    ap.add_argument('--out', default='results/load.jsonl')
    a = ap.parse_args()
    cell, truth = Cell(WEIGHTS), Truth()
    try:
        cell.wait_ready()
        for i in range(a.repeat):
            reset(cell, truth, 301 + i)
            zone = 'AB'[i % 2]
            cell.mob.go(*ZONES[zone], 0.0)
            cell.mob.go_dock()
            t = truth.get()['turtlebot3']
            est = cell.mob.pose()
            rec = {'rep': i, 'from': zone,
                   'amcl_err_m': round(math.dist(est[:2], (t['x'], t['y'])), 4), 'loads': []}
            for slot, color in enumerate(('red', 'blue')):
                log = []
                r = cell.load(color, slot, log)
                st = truth.get()
                rob = (st['turtlebot3']['x'], st['turtlebot3']['y'], st['turtlebot3']['yaw'])
                b = st[f'box_{color}']
                rec['loads'].append({
                    'color': color, 'ok': r['ok'], 'error': r['error'],
                    'tray_seen': next((x['extra'] for x in log if x['step'] == 'tray seen'), None),
                    'box_z': round(b['z'], 3),
                    'slot_err_m': round(math.dist((b['x'], b['y']), slot_world(slot, rob)), 4)})
            print(json.dumps(rec), flush=True)
            with open(a.out, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec) + '\n')
        reset(cell, truth, 301)
        cell.mob.set_initial_pose(*DOCK)
    finally:
        cell.close()


if __name__ == '__main__':
    main()
