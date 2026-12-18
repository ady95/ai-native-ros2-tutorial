#!/usr/bin/env python3
"""43-1: 실행 중인 ROS 2·Gazebo 프로세스의 CPU·메모리와 실시간 비율(RTF)을 잰다.

같은 GZ_PARTITION 환경 변수를 물려받은 프로세스만 고른다(42-3 함정 4와 같은 방법).
명령줄 패턴으로 고르면 측정 스크립트 자신이나 다른 실험이 섞이기 쉽다.

사용법:
  python3 perf_probe.py --partition <GZ_PARTITION 값> --duration 120 --out perf.json
  (ROS 2 환경을 source하고, 측정 대상과 같은 ROS_DOMAIN_ID로 실행)

출력 JSON:
  rtf       : 1초 창마다 잰 (시뮬레이션 시간 증가 / 실제 시간 증가)의 평균·최소
  processes : 프로세스별 CPU %(코어 1개 = 100 %) 평균·최대, 최대 RSS(MB)
  total_cpu : 고른 프로세스 전체의 CPU % 평균
"""
import argparse
import json
import os
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

TICK = os.sysconf('SC_CLK_TCK')


def proc_name(pid):
    """노드 이름(__node:=)이 있으면 그것을, 없으면 실행 파일·스크립트 이름을 쓴다."""
    try:
        args = open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0')
    except OSError:
        return None
    args = [a.decode(errors='replace') for a in args if a]
    if not args:
        return None
    for a in args:
        if a.startswith('__node:='):
            return a.split(':=', 1)[1]
    if any(a.endswith(('.world', '.sdf')) for a in args):
        return 'gz sim'                  # Gazebo 서버는 명령줄이 월드 파일 이름으로 바뀌어 보인다
    if os.path.basename(args[0]).startswith('python') and len(args) > 1:
        # ros2 run의 파이썬 노드는 'python3 <설치 경로>/<실행 이름>'
        if args[1] == '-c' or args[1].startswith('-'):
            return 'python3'
        return os.path.basename(args[1])
    return os.path.basename(args[0])


def targets(key, skip):
    out = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        p = int(pid)
        if p in skip:
            continue
        try:
            env = open(f'/proc/{pid}/environ', 'rb').read().split(b'\0')
        except OSError:
            continue
        if key in env:
            out[p] = proc_name(p)
    return out


def cpu_ticks(pid):
    try:
        f = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
        rss = int(open(f'/proc/{pid}/statm').read().split()[1]) * os.sysconf('SC_PAGE_SIZE')
        return int(f[11]) + int(f[12]), rss
    except (OSError, IndexError):
        return None, None


class ClockProbe(Node):
    def __init__(self):
        super().__init__('perf_probe')
        self.sim = None
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)

    def on_clock(self, msg):
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--partition', required=True, help='측정 대상의 GZ_PARTITION 값')
    ap.add_argument('--duration', type=float, default=120.0, help='측정 시간(실제 시간, 초)')
    ap.add_argument('--out', default='perf.json')
    args = ap.parse_args()

    key = ('GZ_PARTITION=' + args.partition).encode()
    skip, p = set(), os.getpid()
    while p > 1:                       # 자신과 조상 프로세스는 빼기
        skip.add(p)
        p = int(open(f'/proc/{p}/stat').read().rsplit(')', 1)[1].split()[1])

    rclpy.init()
    node = ClockProbe()
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))

    stats, rtfs = {}, []
    prev, prev_wall, prev_sim = {}, time.monotonic(), None
    t_end = prev_wall + args.duration
    while not stop and time.monotonic() < t_end:
        until = time.monotonic() + 1.0
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        wall = time.monotonic()
        dt = wall - prev_wall
        if prev_sim is not None and node.sim is not None and node.sim > prev_sim:
            rtfs.append((node.sim - prev_sim) / dt)
        prev_sim, prev_wall = node.sim, wall
        cur = {}
        for pid, name in targets(key, skip).items():
            ticks, rss = cpu_ticks(pid)
            if ticks is None:
                continue
            cur[pid] = ticks
            if pid in prev:
                s = stats.setdefault((pid, name), {'cpu': [], 'rss': 0})
                s['cpu'].append((ticks - prev[pid]) / TICK / dt * 100)
                s['rss'] = max(s['rss'], rss)
        prev = cur

    procs = []
    for (pid, name), s in stats.items():
        procs.append({'pid': pid, 'name': name,
                      'cpu_mean': round(sum(s['cpu']) / len(s['cpu']), 1),
                      'cpu_max': round(max(s['cpu']), 1),
                      'rss_mb': round(s['rss'] / 2**20)})
    procs.sort(key=lambda x: -x['cpu_mean'])
    result = {
        'samples': len(rtfs),
        'rtf_mean': round(sum(rtfs) / len(rtfs), 3) if rtfs else None,
        'rtf_min': round(min(rtfs), 3) if rtfs else None,
        'total_cpu': round(sum(x['cpu_mean'] for x in procs), 1),
        'total_rss_mb': sum(x['rss_mb'] for x in procs),
        'processes': procs,
    }
    with open(args.out, 'w') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in result.items() if k != 'processes'}))
    for x in procs[:12]:
        print(f"{x['cpu_mean']:6.1f} % (최대 {x['cpu_max']:6.1f})  {x['rss_mb']:5d} MB  {x['name']}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
