"""저장한 지도(map.yaml + map.pgm)의 칸을 세어 품질 지표를 JSON으로 낸다.

사용법: ros2 run map_lab map_quality <map.yaml> [<map.yaml> ...]
판정은 map_server와 같은 규칙을 쓴다: 점유 확률 p = (255 - 픽셀) / 255 (negate: 0일 때),
p > occupied_thresh 점유, p < free_thresh 빈 곳, 그 사이 미지(unknown).
"""
import json
import os
import sys

import yaml


def read_pgm(path):
    """P5(바이너리) PGM을 읽어 (폭, 높이, 픽셀 바이트)를 돌려준다."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos)
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    if tokens[0] != b'P5':
        raise ValueError(f'P5 PGM만 지원합니다: {tokens[0]!r}')
    width, height, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError('8비트 PGM만 지원합니다')
    return width, height, data[pos + 1:pos + 1 + width * height]


def classify(pixels, occupied_thresh, free_thresh, negate=0):
    counts = {'free': 0, 'occupied': 0, 'unknown': 0}
    for v in pixels:
        p = v / 255.0 if negate else (255 - v) / 255.0
        if p > occupied_thresh:
            counts['occupied'] += 1
        elif p < free_thresh:
            counts['free'] += 1
        else:
            counts['unknown'] += 1
    return counts


def quality(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), meta['image'])
    width, height, pixels = read_pgm(image)
    c = classify(pixels, meta['occupied_thresh'], meta['free_thresh'], meta.get('negate', 0))
    res = meta['resolution']
    cell = res * res
    known = c['free'] + c['occupied']
    return {
        'map': os.path.basename(yaml_path),
        'size_cells': [width, height],
        'resolution_m': res,
        'size_m': [round(width * res, 2), round(height * res, 2)],
        'origin': [round(v, 3) for v in meta['origin']],
        'cells': c,
        'free_area_m2': round(c['free'] * cell, 2),
        'occupied_area_m2': round(c['occupied'] * cell, 2),
        'known_ratio': round(known / (width * height), 3),
    }


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    print(json.dumps([quality(p) for p in sys.argv[1:]], indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
