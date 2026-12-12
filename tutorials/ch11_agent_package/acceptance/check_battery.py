#!/usr/bin/env python3
"""battery_monitor 계약 검사기 — 실행 중인 노드를 토픽·서비스·파라미터로만 관찰한다.

평가 대상 코드를 import하지 않는다. 노드는 window:=3으로 떠 있어야 한다.
결과를 JSON 한 줄로 출력한다.
"""
import json
import sys
import time

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

TL = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Probe:

    def __init__(self):
        self.node = rclpy.create_node('battery_acceptance')
        self.states, self.averages = [], []
        self.pub = self.node.create_publisher(Float32, '/battery/voltage', 10)
        self.node.create_subscription(String, '/battery/state',
                                      lambda m: self.states.append(m.data), TL)
        self.node.create_subscription(Float32, '/battery/average',
                                      lambda m: self.averages.append(m.data), 10)
        self.reset = self.node.create_client(Trigger, '/battery/reset')
        self.setp = self.node.create_client(SetParameters, '/battery_monitor/set_parameters')

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def send(self, values):
        for v in values:
            self.pub.publish(Float32(data=float(v)))
            self.spin(0.15)
        self.spin(0.3)

    def call(self, client, req, timeout=3.0):
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def set_param(self, name, value):
        if isinstance(value, int):
            pv = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
        else:
            pv = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
        res = self.call(self.setp, SetParameters.Request(parameters=[Parameter(name=name,
                                                                                value=pv)]))
        return None if res is None else res.results[0].successful


def main():
    rclpy.init()
    p = Probe()
    items = {}

    ready = p.reset.wait_for_service(timeout_sec=15.0) and \
        p.setp.wait_for_service(timeout_sec=5.0)
    # 구독자·발행자 연결 대기
    end = time.monotonic() + 10
    while p.pub.get_subscription_count() == 0 and time.monotonic() < end:
        p.spin(0.1)
    items['interface'] = bool(ready and p.pub.get_subscription_count() > 0)
    if not items['interface']:
        print(json.dumps({'items': items, 'passed': 0, 'total': 8}))
        return 1

    p.send([12.0, 12.0, 12.0])
    items['initial_ok'] = p.states == ['OK']

    p.averages.clear()
    p.send([11.0, 10.4])                       # window 3: [12, 11, 10.4]
    items['moving_average'] = (len(p.averages) == 2
                               and abs(p.averages[0] - 35.0 / 3) < 0.01
                               and abs(p.averages[1] - 33.4 / 3) < 0.01)

    p.send([10.8] * 3 + [10.0] * 3)
    items['degrade'] = p.states == ['OK', 'LOW', 'CRITICAL']

    n = len(p.states)
    p.send([10.6] * 3)                         # 평균 10.6 < 10.5 + 0.2 → 그대로
    stay_critical = len(p.states) == n
    p.send([10.95] * 3)                        # 10.72 이상 → LOW
    p.send([11.1] * 3)                         # 11.1 < 11.0 + 0.2 → 그대로 LOW
    stay_low = p.states[n:] == ['LOW']
    p.send([11.5] * 3)                         # 11.23 이상 → OK
    items['hysteresis'] = stay_critical and stay_low and p.states[n:] == ['LOW', 'OK']

    late = []
    sub = p.node.create_subscription(String, '/battery/state', lambda m: late.append(m.data), TL)
    p.spin(2.0)
    items['latched_state'] = late == ['OK']
    p.node.destroy_subscription(sub)

    res = p.call(p.reset, Trigger.Request())
    n = len(p.states)
    p.send([10.8])                             # 샘플이 지워졌다면 평균 10.8 → LOW
    items['reset'] = bool(res and res.success) and p.states[n:] == ['LOW']

    items['param_validation'] = (p.set_param('critical_threshold', 11.5) is False
                                 and p.set_param('window', 0) is False
                                 and p.set_param('low_threshold', 12.0) is True)

    passed = sum(items.values())
    print(json.dumps({'items': items, 'passed': passed, 'total': 8,
                      'states': p.states}, ensure_ascii=False))
    p.node.destroy_node()
    rclpy.shutdown()
    return 0 if passed == 8 else 1


if __name__ == '__main__':
    sys.exit(main())
