"""센서 자동 점검: 명세(YAML)에 적은 토픽의 주기·frame_id·값을 시뮬레이션 시간 기준으로 측정·판정한다.

ros2 run sensor_check checker --ros-args -p use_sim_time:=true -p spec:=<명세 파일>
결과는 JSON으로 출력하고, 하나라도 실패하면 종료 코드 1.
"""
import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_check.stats import front_index, judge_rate, judge_stat, rate_from_stamps
from sensor_msgs.msg import Image, Imu, LaserScan
import yaml

TYPES = {'sensor_msgs/msg/LaserScan': LaserScan, 'sensor_msgs/msg/Imu': Imu,
         'sensor_msgs/msg/Image': Image}


def extract(name, msg):
    """명세의 checks 이름 → 메시지에서 값 하나 꺼내기."""
    if name == 'front_range':
        return msg.ranges[front_index(msg.angle_min, msg.angle_increment, len(msg.ranges))]
    if name == 'acc_z':
        return msg.linear_acceleration.z
    if name == 'gyro_z':
        return msg.angular_velocity.z
    raise ValueError(f'모르는 점검 항목: {name}')


class Checker(Node):
    def __init__(self):
        super().__init__('sensor_checker')
        self.declare_parameter('spec', '')
        with open(self.get_parameter('spec').value, encoding='utf-8') as f:
            self.spec = yaml.safe_load(f)
        self.data = {}
        self.t0 = None
        for topic, s in self.spec['topics'].items():
            self.data[topic] = {'stamps': [], 'frames': set(), 'values': {}, 'last': None}
            # 센서 데이터 QoS(BEST_EFFORT)로 구독하면 RELIABLE·BEST_EFFORT 발행자 모두에 붙는다
            self.create_subscription(TYPES[s['type']], topic,
                                     lambda m, t=topic: self.on_msg(t, m), qos_profile_sensor_data)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_msg(self, topic, msg):
        if self.t0 is None:
            return
        d = self.data[topic]
        d['stamps'].append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        d['frames'].add(msg.header.frame_id)
        d['last'] = msg
        for name in self.spec['topics'][topic].get('checks', {}):
            if name != 'size':
                d['values'].setdefault(name, []).append(extract(name, msg))

    def finished(self):
        if self.t0 is None:
            if self.now_s() > 0.0:
                self.t0 = self.now_s()
            return False
        return self.now_s() - self.t0 >= self.spec.get('duration', 10.0)

    def report(self):
        out, all_ok = {}, True
        for topic, s in self.spec['topics'].items():
            d = self.data[topic]
            r = {'count': len(d['stamps'])}
            if 'rate' in s:
                r['rate'] = judge_rate(rate_from_stamps(d['stamps']), s['rate']['expected'],
                                       s['rate']['tolerance'])
            if 'frame_id' in s:
                r['frame_id'] = {'measured': sorted(d['frames']), 'expected': s['frame_id'],
                                 'pass': d['frames'] == {s['frame_id']}}
            for name, c in s.get('checks', {}).items():
                if name == 'size':
                    m = d['last']
                    got = None if m is None else {'width': m.width, 'height': m.height,
                                                  'encoding': m.encoding}
                    r['size'] = {'measured': got, 'expected': c, 'pass': got == c}
                else:
                    r[name] = judge_stat(d['values'].get(name, []), c.get('mean'),
                                         c.get('tolerance'), c.get('max_std'))
            ok = r['count'] > 0 and all(v['pass'] for v in r.values() if isinstance(v, dict))
            r['pass'] = ok
            all_ok = all_ok and ok
            out[topic] = r
        return {'pass': all_ok, 'duration_s': self.spec.get('duration', 10.0), 'topics': out}


def main():
    rclpy.init()
    node = Checker()
    while rclpy.ok() and not node.finished():
        rclpy.spin_once(node, timeout_sec=0.05)
    rep = node.report()
    print(json.dumps(rep, ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if rep['pass'] else 1)


if __name__ == '__main__':
    main()
