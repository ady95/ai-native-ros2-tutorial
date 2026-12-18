"""41-2: rosbag2 기록(MCAP, sqlite3)을 읽어 장애 단서를 요약한다.

사용: ros2 run scan_guard bag_report <bag 폴더> [--json] [--compare <원본> <처리본>]

시각은 모두 기록 시작부터의 초. 기록을 --use-sim-time으로 했다면 시뮬레이션 시각이다.
- 토픽별 개수, 평균 주기
- 센서 토픽(SENSOR_TYPES)만 추가로 본다. 이벤트성 토픽(amcl_pose, BT 로그)은 원래 띄엄띄엄이다
  - 끊긴 구간(평소 간격의 5배 이상이고 0.5 s 이상), 기록이 끝나기 1 s 넘게 전에 멈춤
  - 기록 시각 - 헤더 시각(지연). 절댓값이 0.2 s 넘는 메시지 수와 처음 나온 시각
    (음수는 헤더가 기록보다 미래 = 시계가 다르다. 41-4에서 에이전트가 찾은 빈틈)
  - 헤더 frame_id가 /tf, /tf_static에 없으면 표시 (앞의 '/'는 무시. TurtleBot3는 '/base_link'로 낸다)
- /rosout의 WARN 이상을 노드·문장별로 묶어(숫자는 #로 바꿔 같은 문장으로 본다) 개수와 처음·마지막 시각
- Nav2 navigate_to_pose 목표의 상태 변화, /cmd_vel이 2 s 넘게 0인 구간
- --compare /scan /scan_guarded: 같은 헤더 시각의 LaserScan 쌍에서 처리본이 원본 값을 inf로 지운 것
  말고 다른 값으로 바꾼 메시지를 센다. 개수·주기·지연으로는 안 보이는 내용 오염을 찾는다
  원본에 유효값이 있는데 처리본이 전부 inf인 메시지, 짝이 하나도 없는 경우(시각을 바꿨다)도 알린다
"""
from collections import defaultdict
import json
import math
import re
import statistics
import sys

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

STATUS = {1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING', 4: 'SUCCEEDED',
          5: 'CANCELED', 6: 'ABORTED'}
LEVEL = {30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
SENSOR_TYPES = {'sensor_msgs/msg/LaserScan', 'sensor_msgs/msg/Imu', 'sensor_msgs/msg/Image',
                'sensor_msgs/msg/CompressedImage', 'sensor_msgs/msg/PointCloud2',
                'sensor_msgs/msg/JointState', 'nav_msgs/msg/Odometry'}


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    classes = {name: get_message(t) for name, t in types.items()}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        yield topic, types[topic], deserialize_message(data, classes[topic]), t_ns * 1e-9


def stamp_s(msg):
    header = getattr(msg, 'header', None)
    if header is None or not hasattr(header, 'stamp'):
        return None
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def find_gaps(times, t_start):
    if len(times) < 3:
        return []
    diffs = [b - a for a, b in zip(times, times[1:])]
    limit = max(5 * statistics.median(diffs), 0.5)
    return [(round(a - t_start, 2), round(b - a, 2))
            for a, b, d in zip(times, times[1:], diffs) if d >= limit]


def compare_scans(path, raw_topic, out_topic):
    raw, changed, t_start, total, emptied = {}, [], None, 0, 0
    for topic, _, msg, t in read_bag(path):
        t_start = t if t_start is None else t_start
        if topic not in (raw_topic, out_topic):
            continue
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if topic == raw_topic:
            raw[key] = msg.ranges
        elif topic == out_topic and key in raw:
            total += 1
            n = sum(1 for a, b in zip(raw[key], msg.ranges) if b != a and b != float('inf'))
            if n:
                changed.append((round(t - t_start, 2), n))
            if (any(math.isfinite(a) for a in raw[key])
                    and not any(math.isfinite(b) for b in msg.ranges)):
                emptied += 1
    return {'pairs': total, 'changed_msgs': len(changed), 'emptied_msgs': emptied,
            'first_s': changed[0][0] if changed else None,
            'last_s': changed[-1][0] if changed else None,
            'max_values_changed': max((n for _, n in changed), default=0)}


def analyze(path):
    times = defaultdict(list)
    types, lat, frames, tf_frames = {}, defaultdict(list), defaultdict(set), set()
    logs = {}
    goals = defaultdict(list)
    stops, stop_since = [], None
    t_start = None
    for topic, typ, msg, t in read_bag(path):
        t_start = t if t_start is None else t_start
        times[topic].append(t)
        types[topic] = typ
        s = stamp_s(msg) if typ in SENSOR_TYPES else None
        if s is not None and s > 0:
            lat[topic].append((t - s, t))
            if msg.header.frame_id:
                frames[topic].add(msg.header.frame_id.lstrip('/'))
        if typ == 'tf2_msgs/msg/TFMessage':
            for tr in msg.transforms:
                tf_frames.update((tr.header.frame_id.lstrip('/'), tr.child_frame_id.lstrip('/')))
        elif typ == 'rcl_interfaces/msg/Log' and msg.level >= 30:
            text = re.sub(r'\d+(\.\d+)?', '#', msg.msg)[:90]
            key = (LEVEL.get(msg.level, msg.level), msg.name, text)
            first, last, n = logs.get(key, (t, t, 0))
            logs[key] = (first, t, n + 1)
        elif typ == 'action_msgs/msg/GoalStatusArray' and 'navigate_to_pose' in topic:
            for st in msg.status_list:
                gid = bytes(st.goal_info.goal_id.uuid).hex()[:8]
                name = STATUS.get(st.status, st.status)
                if not goals[gid] or goals[gid][-1][1] != name:
                    goals[gid].append((round(t - t_start, 2), name))
        elif topic == '/cmd_vel':
            tw = msg.twist if hasattr(msg, 'twist') else msg
            moving = abs(tw.linear.x) > 1e-3 or abs(tw.angular.z) > 1e-3
            if not moving and stop_since is None:
                stop_since = t
            elif moving and stop_since is not None:
                if t - stop_since > 2.0:
                    stops.append((round(stop_since - t_start, 2), round(t - stop_since, 2)))
                stop_since = None
    report = {'bag': path, 'topics': {}, 'rosout': [], 'nav_goals': goals, 'cmd_vel_stops': stops}
    t_end = max(ts[-1] for ts in times.values())
    for topic, ts in sorted(times.items()):
        span = ts[-1] - ts[0]
        sensor = types[topic] in SENSOR_TYPES
        item = {'type': types[topic], 'count': len(ts),
                'hz': round((len(ts) - 1) / span, 1) if span > 0 else None,
                'first_s': round(ts[0] - t_start, 2), 'last_s': round(ts[-1] - t_start, 2),
                'gaps': find_gaps(ts, t_start) if sensor else [],
                'stopped_early': sensor and t_end - ts[-1] > 1.0}
        if lat[topic]:
            values = [d for d, _ in lat[topic]]
            late = [t for d, t in lat[topic] if abs(d) > 0.2]
            item['latency_s'] = {'median': round(statistics.median(values), 3),
                                 'min': round(min(values), 3), 'max': round(max(values), 3),
                                 'over_0.2s': len(late),
                                 'first_over_s': round(late[0] - t_start, 2) if late else None}
        if frames[topic]:
            item['frames'] = sorted(frames[topic])
            unknown = sorted(f for f in frames[topic] if tf_frames and f not in tf_frames)
            if unknown:
                item['frames_not_in_tf'] = unknown
        report['topics'][topic] = item
    for (level, node, text), (first, last, n) in sorted(logs.items(), key=lambda kv: kv[1][0]):
        report['rosout'].append({'level': level, 'node': node, 'msg': text, 'count': n,
                                 'first_s': round(first - t_start, 2),
                                 'last_s': round(last - t_start, 2)})
    return report


def print_text(r):
    print(f"bag: {r['bag']}")
    print('[토픽]')
    for topic, it in r['topics'].items():
        line = f"  {topic:42s} {it['count']:6d}개 {it['hz'] or 0:7.1f} Hz"
        if it['gaps']:
            line += '  끊김 ' + ', '.join(f'{s}s부터 {d}s' for s, d in it['gaps'][:3])
        if 'latency_s' in it and it['latency_s']['over_0.2s']:
            la = it['latency_s']
            line += (f"  지연>0.2s {la['over_0.2s']}개"
                     f"(범위 {la['min']}~{la['max']}s, {la['first_over_s']}s부터)")
        if 'frames_not_in_tf' in it:
            line += f"  TF에 없는 frame {it['frames_not_in_tf']}"
        if it['stopped_early']:
            line += f"  {it['last_s']}s에 멈춤"
        print(line)
    print('[rosout WARN 이상]')
    for log in r['rosout'][:15]:
        print(f"  {log['first_s']:7.1f}~{log['last_s']:7.1f}s {log['count']:4d}회 "
              f"{log['level']} {log['node']}: {log['msg']}")
    print('[navigate_to_pose 목표]')
    for gid, changes in r['nav_goals'].items():
        print(f'  {gid}: ' + ' → '.join(f'{name}({t}s)' for t, name in changes))
    print('[cmd_vel 2 s 넘게 정지]')
    for start, dur in r['cmd_vel_stops']:
        print(f'  {start}s부터 {dur}s')
    if 'compare' in r:
        c = r['compare']
        print(f"[원본 대비 값이 바뀐 메시지] {c['changed_msgs']}/{c['pairs']}개", end='')
        if c['changed_msgs']:
            print(f" ({c['first_s']}~{c['last_s']}s,"
                  f" 메시지당 최대 {c['max_values_changed']}개 값)", end='')
        print()
        print(f"[원본엔 유효값이 있는데 전부 inf가 된 메시지] {c['emptied_msgs']}/{c['pairs']}개")
        if not c['pairs']:
            print('  헤더 시각이 같은 쌍이 없습니다. 처리본이 시각을 바꿨을 수 있습니다')


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')][:1]
    if not args:
        print(__doc__)
        sys.exit(1)
    report = analyze(args[0])
    if '--compare' in sys.argv:
        i = sys.argv.index('--compare')
        report['compare'] = compare_scans(args[0], sys.argv[i + 1], sys.argv[i + 2])
    if '--json' in sys.argv:
        print(json.dumps(report, ensure_ascii=False, indent=1))
    else:
        print_text(report)
