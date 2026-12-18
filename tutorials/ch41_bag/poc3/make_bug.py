"""41-4 PoC 3: 깨끗한 scan_guard 패키지 사본에 버그 하나를 심는다.

사용: python3 make_bug.py <패키지 사본 폴더> <frame|clock|swap|mirror>
- 장애 주입 노드(fault_injector)는 지운다. 에이전트가 볼 제품 코드에는 없어야 한다
- 정답을 알려 주는 주석도 지운다
"""
import os
import sys

HINT = ('- 헤더(시각, frame_id)는 원본을 그대로 유지한다. '
        '시각을 새로 찍으면 TF와 어긋난다\n')
BUGS = {
    # 프레임 이름을 직접 적었다 (TF에는 base_scan만 있다)
    'frame': [('scan_guard.py', '        out.header = msg.header\n',
               '        out.header.stamp = msg.header.stamp\n'
               '        out.header.frame_id = "laser"\n')],
    # 시각을 시스템 시계로 새로 찍었다 (시뮬레이션 시각과 수십 년 차이)
    'clock': [('scan_guard.py', '        out.header = msg.header\n',
               '        out.header.frame_id = msg.header.frame_id\n'
               '        out.header.stamp = Clock().now().to_msg()\n'),
              ('scan_guard.py', 'import rclpy\n',
               'import rclpy\nfrom rclpy.clock import Clock\n')],
    # 인자 순서를 바꿔 불렀다 (모든 값이 inf가 된다)
    'swap': [('scan_guard.py', 'clean_ranges(msg.ranges, msg.range_min, self.max_range)',
              'clean_ranges(msg.ranges, self.max_range, msg.range_min)')],
    # 각도 방향을 반대로 알고 배열을 뒤집었다 (좌우가 바뀐다)
    'mirror': [('scan_guard.py', 'clean_ranges(msg.ranges, msg.range_min',
                'clean_ranges(msg.ranges[::-1], msg.range_min')],
}


def replace(path, old, new):
    with open(path, encoding='utf-8') as f:
        text = f.read()
    if old not in text:
        raise SystemExit(f'{path}: 바꿀 문장을 찾지 못했습니다: {old!r}')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(text.replace(old, new, 1))


def main():
    pkg, bug = sys.argv[1], sys.argv[2]
    code = os.path.join(pkg, 'scan_guard')
    os.remove(os.path.join(code, 'fault_injector.py'))
    replace(os.path.join(pkg, 'setup.py'),
            "            'fault_injector = scan_guard.fault_injector:main',\n", '')
    replace(os.path.join(code, 'scan_guard.py'), HINT, '')
    for name, old, new in BUGS[bug]:
        replace(os.path.join(code, name), old, new)


if __name__ == '__main__':
    main()
