"""cell.py의 배치로 Nav2 지도 두 장을 만든다 (ROS 불필요).

- map/cell46.*    위치 추정(AMCL)과 경로 계획에 쓰는 지도. LiDAR에 실제로 보이는 벽만 그린다
- map/keepout46.* 들어가면 안 되는 곳(로봇팔 작업 영역, 구역 C)만 그린 마스크. Nav2 keepout 필터가 쓴다

SLAM으로 지도를 그리는 대신(23장) 월드를 만든 숫자로 바로 그리므로, 지도 원점이 월드 원점과 정확히 같다.
처음에는 금지 구역도 cell46 지도에 벽처럼 그렸다. 그러자 LiDAR에 보이지 않는 '벽' 때문에 AMCL이
상하차 위치에서 5~10 cm 틀렸다(46-2). 그래서 둘을 나눴다.

    python3 make_map.py
"""
import os

from cell import ARM_AREA, ROOM, ZONE_C

RES = 0.05
ORIGIN = (-1.5, -1.7)
SIZE = (120, 100)                    # 셀 수 (6.0 m × 5.0 m)
WALL = 0.1


def in_room(x, y, pad=0.0):
    return ROOM['x'][0] - pad <= x <= ROOM['x'][1] + pad and \
        ROOM['y'][0] - pad <= y <= ROOM['y'][1] + pad


def wall(x, y):
    return in_room(x, y, WALL) and not in_room(x, y)


def keepout(x, y):
    return any(a['x'][0] <= x <= a['x'][1] and a['y'][0] <= y <= a['y'][1]
               for a in (ARM_AREA, ZONE_C))


def write(name, cell_value):
    here = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'map')
    os.makedirs(here, exist_ok=True)
    w, h = SIZE
    rows = []
    for j in range(h - 1, -1, -1):              # PGM 첫 줄이 지도 위쪽(y 최대)
        y = ORIGIN[1] + (j + 0.5) * RES
        rows.append(bytes(cell_value(ORIGIN[0] + (i + 0.5) * RES, y) for i in range(w)))
    with open(os.path.join(here, name + '.pgm'), 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode() + b''.join(rows))
    with open(os.path.join(here, name + '.yaml'), 'w', encoding='utf-8') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\n'
                f'resolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'map/{name}.pgm', w, 'x', h)


def main():
    # 0 = 점유(검정), 254 = 빈 곳(흰색), 205 = 모름(회색)
    write('cell46', lambda x, y: 0 if wall(x, y) else (254 if in_room(x, y) else 205))
    write('keepout46', lambda x, y: 0 if keepout(x, y) else 254)


if __name__ == '__main__':
    main()
