"""41-4 PoC 3: 기록에서 scan_guard의 계약을 확인한다. ROS 실행 없이 bag만 읽는다.

계약: /scan_guarded는 /scan과 같은 헤더(시각, frame_id)로 거의 모든 메시지를 내고,
      range_min~3.5 m 안의 유효한 값은 같은 자리에 그대로 남긴다.
사용: python3 check_contract.py <bag> → JSON 한 줄, 통과하면 종료 코드 0
"""
import json
import math
import sys

from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import LaserScan


def key(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


def valid(msg):
    return [i for i, r in enumerate(msg.ranges) if math.isfinite(r) and msg.range_min <= r <= 3.5]


def kept(raw, out):
    return sum(1 for i in valid(raw) if i < len(out.ranges) and out.ranges[i] == raw.ranges[i])


def main():
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/scan_guarded']))
    scans, guarded = {}, []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, LaserScan)
        if topic == '/scan':
            scans[key(msg)] = msg
        else:
            guarded.append(msg)
    matched = [(scans[key(g)], g) for g in guarded if key(g) in scans]
    raw_valid = sum(len(valid(s)) for s, _ in matched)
    out = {
        'scan': len(scans), 'guarded': len(guarded),
        'count_ratio': round(len(guarded) / max(len(scans), 1), 3),
        'stamp_match_ratio': round(len(matched) / max(len(guarded), 1), 3),
        'frame_mismatch': sum(s.header.frame_id != g.header.frame_id for s, g in matched),
        'valid_ratio': round(sum(kept(s, g) for s, g in matched) / max(raw_valid, 1), 3),
    }
    out['ok'] = (out['count_ratio'] >= 0.9 and out['stamp_match_ratio'] >= 0.95
                 and out['frame_mismatch'] == 0 and out['valid_ratio'] >= 0.95)
    print(json.dumps(out))
    sys.exit(0 if out['ok'] else 1)


if __name__ == '__main__':
    main()
