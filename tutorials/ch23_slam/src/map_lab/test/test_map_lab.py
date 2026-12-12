import os
from types import SimpleNamespace

import pytest

from map_lab.map_quality import classify, quality, read_pgm
from map_lab.wander import decide, sector


def write_map(tmp_path, pixels, width, height):
    pgm = tmp_path / 'm.pgm'
    pgm.write_bytes(b'P5\n# test\n%d %d\n255\n' % (width, height) + bytes(pixels))
    (tmp_path / 'm.yaml').write_text(
        'image: m.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.0, -2.0, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(tmp_path / 'm.yaml')


def test_read_pgm_with_comment(tmp_path):
    write_map(tmp_path, [0, 205, 254, 254], 2, 2)
    w, h, px = read_pgm(os.path.join(tmp_path, 'm.pgm'))
    assert (w, h, list(px)) == (2, 2, [0, 205, 254, 254])


def test_classify_map_saver_values():
    # map_saver의 trinary 출력: 점유 0, 미지 205, 빈 곳 254. 저장 파일의 free_thresh는 0.196
    c = classify(bytes([0, 205, 254, 254]), 0.65, 0.196)
    assert c == {'free': 2, 'occupied': 1, 'unknown': 1}


def test_free_thresh_025_turns_unknown_into_free():
    # 미지 205의 점유 확률은 (255-205)/255 = 0.19608. free_thresh를 0.25로 바꾸면 빈 곳이 된다
    c = classify(bytes([0, 205, 254, 254]), 0.65, 0.25)
    assert c == {'free': 3, 'occupied': 1, 'unknown': 0}


def test_quality(tmp_path):
    path = write_map(tmp_path, [254] * 6 + [0] * 2 + [205] * 2, 5, 2)
    q = quality(path)
    assert q['cells'] == {'free': 6, 'occupied': 2, 'unknown': 2}
    assert q['free_area_m2'] == pytest.approx(0.02)   # 6칸 × 0.05² = 0.015 → 소수 둘째 자리 반올림
    assert q['known_ratio'] == pytest.approx(0.8)
    assert q['size_m'] == [0.25, 0.1]


def fake_scan(front, left, right):
    ranges = [3.5] * 360
    for deg in range(-25, 26):
        ranges[deg % 360] = front
    for deg in range(30, 91):
        ranges[deg] = left
    for deg in range(-90, -29):
        ranges[deg % 360] = right
    return SimpleNamespace(ranges=ranges, angle_min=0.0, angle_increment=0.0174533,
                           range_min=0.12, range_max=3.5)


def test_sector_and_decide():
    s = fake_scan(0.4, 2.0, 0.5)
    assert sector(s, 0, 50) == pytest.approx(0.4)
    assert sector(s, 60, 60) == pytest.approx(2.0)
    v, w = decide(sector(s, 0, 50), sector(s, 60, 60), sector(s, -60, 60))
    assert v == 0.0 and w > 0        # 앞이 막혔고 왼쪽이 넓다 → 왼쪽으로 회전
    v, w = decide(2.0, 1.0, 1.0)
    assert v > 0 and w == pytest.approx(0.0)
