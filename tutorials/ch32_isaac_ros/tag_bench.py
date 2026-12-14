#!/usr/bin/env python3
"""AprilTag 검출 노드의 처리량·지연·자원 사용량을 잰다 (32-3).

replay.py가 현재 시각을 붙여 보낸 영상에 대해, 검출 결과의 수신 주기와 지연
(수신 시각 - 입력 stamp), 검출 노드 프로세스의 CPU 사용률, GPU 사용률을
같은 시간 창에서 함께 측정해 JSON 한 줄로 출력한다.

예)
  python3 tag_bench.py --topic /tag_detections \
      --type isaac_ros_apriltag_interfaces/msg/AprilTagDetectionArray \
      --proc component_container --duration 20
  python3 tag_bench.py --topic /detections \
      --type apriltag_msgs/msg/AprilTagDetectionArray \
      --proc apriltag_node --duration 20
"""
import argparse
import json
import os
import statistics
import subprocess
import time

import rclpy
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message

CLK_TCK = os.sysconf('SC_CLK_TCK')


def find_pid(name):
    """실행 파일 이름(argv[0])에 name이 들어간 첫 프로세스의 PID.

    `ros2 run`·`bash -c` 같은 실행기는 명령줄 뒤쪽에 같은 이름을 품고 있으므로
    명령줄 전체가 아니라 argv[0]만 본다.
    """
    for pid in sorted(int(p) for p in os.listdir('/proc') if p.isdigit()):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                argv0 = f.read().split(b'\0')[0].decode(errors='ignore')
        except OSError:
            continue
        if name in os.path.basename(argv0):
            return pid
    return None


def cpu_ticks(pid):
    with open(f'/proc/{pid}/stat') as f:
        fields = f.read().rsplit(')', 1)[1].split()
    return int(fields[11]) + int(fields[12])  # utime + stime


def gpu_util():
    try:
        out = subprocess.check_output(
            ['nvidia-smi', '--query-gpu=utilization.gpu',
             '--format=csv,noheader,nounits'], text=True, timeout=5)
        return float(out.split()[0])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', required=True)
    ap.add_argument('--type', required=True)
    ap.add_argument('--in-hz', type=float, default=None, help='입력 주기(기록용)')
    ap.add_argument('--proc', required=True, help='검출 노드 프로세스 이름 일부')
    ap.add_argument('--duration', type=float, default=20.0)
    ap.add_argument('--warmup', type=float, default=3.0)
    ap.add_argument('--label', default='')
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('tag_bench')
    counts = {'out': 0, 'tagged': 0}
    lat_ms = []
    measuring = [False]

    def on_out(msg):
        if measuring[0]:
            counts['out'] += 1
            if len(msg.detections) > 0:
                counts['tagged'] += 1
            # 결과의 stamp = 입력 영상의 stamp (replay.py가 보낸 시각)
            sent = Time.from_msg(msg.header.stamp)
            lat_ms.append((node.get_clock().now() - sent).nanoseconds / 1e6)

    node.create_subscription(get_message(a.type), a.topic, on_out, 10)

    pid = find_pid(a.proc)
    if pid is None:
        raise SystemExit(f'프로세스를 찾지 못함: {a.proc}')

    end_warm = time.monotonic() + a.warmup
    while time.monotonic() < end_warm:
        rclpy.spin_once(node, timeout_sec=0.05)

    measuring[0] = True
    t0, c0 = time.monotonic(), cpu_ticks(pid)
    gpu, next_gpu = [], t0
    while time.monotonic() - t0 < a.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() >= next_gpu:
            g = gpu_util()
            if g is not None:
                gpu.append(g)
            next_gpu += 0.5
    dt, c1 = time.monotonic() - t0, cpu_ticks(pid)

    print(json.dumps({
        'label': a.label,
        'in_hz': a.in_hz,
        'out_hz': round(counts['out'] / dt, 1),
        'tagged_ratio': round(counts['tagged'] / max(counts['out'], 1), 3),
        'cpu_pct': round((c1 - c0) / CLK_TCK / dt * 100, 1),
        'gpu_util_avg': round(sum(gpu) / len(gpu), 1) if gpu else None,
        'lat_ms_p50': round(statistics.median(lat_ms), 1) if lat_ms else None,
        'lat_ms_p95': round(statistics.quantiles(lat_ms, n=20)[18], 1) if len(lat_ms) > 20 else None,
        'seconds': round(dt, 1),
    }, ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
