#!/usr/bin/env python3
"""URDF 파일의 링크·조인트를 요약한다.

사용법: python3 urdf_summary.py <파일.urdf>
"""
import sys
import xml.etree.ElementTree as ET
from collections import Counter


def summarize(path):
    robot = ET.parse(path).getroot()
    links = robot.findall('link')
    joints = robot.findall('joint')
    print(f'로봇 이름: {robot.get("name")}')
    print(f'링크 {len(links)}개, 조인트 {len(joints)}개')
    print('조인트 종류:', dict(Counter(j.get('type') for j in joints)))
    no_inertia = [lk.get('name') for lk in links if lk.find('inertial') is None]
    print('관성 없는 링크:', ', '.join(no_inertia) or '없음')
    print()
    print(f'{"조인트":<28}{"종류":<12}{"부모 → 자식":<44}한계')
    for j in joints:
        parent = j.find('parent').get('link')
        child = j.find('child').get('link')
        lim = j.find('limit')
        limit = ''
        if lim is not None and j.get('type') in ('revolute', 'prismatic'):
            limit = f'{float(lim.get("lower", 0)):.2f} ~ {float(lim.get("upper", 0)):.2f}'
        print(f'{j.get("name"):<28}{j.get("type"):<12}{parent + " → " + child:<44}{limit}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('사용법: python3 urdf_summary.py <파일.urdf>')
    summarize(sys.argv[1])
