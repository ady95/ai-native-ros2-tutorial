"""
39-3: 검증기를 거치지 않고 제어기에 바로 위험한 경로를 보낸다 (안전 정지 노드 시험용, 시뮬레이터 전용).

계획 검증이 버그로 뚫렸거나, 누군가 다른 경로로 명령을 보낸 상황을 흉내 낸다.
    python3 danger_cmd.py table      # 손끝을 작업대 아래로
    python3 danger_cmd.py bin        # 부품 상자 안으로
    python3 danger_cmd.py fast       # 관절 2 rad/s
    python3 danger_cmd.py silent     # 정상 경로지만 heartbeat 없이 (실행기가 죽은 상황)
    python3 danger_cmd.py near       # 검증을 통과하는 경로가 작업대 가까이 간다 (멈추면 오탐)
"""
import argparse
import os
import sys
import time

from rclpy.executors import SingleThreadedExecutor

from std_msgs.msg import Empty
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ch37_tool_calling'))
from ros_tools import make_tools  # noqa: E402, I100
from tool_schema import JOINTS, POSES  # noqa: E402

PICK = POSES['pick_above']
CASES = {   # 이름: (시작 자세, 바꿀 관절, 목표 rad, 시간 s)
    'table': (PICK, 'shoulder_lift_joint', -0.5, 3.0),
    'bin': (PICK, 'shoulder_pan_joint', -0.8, 3.0),
    'fast': (POSES['home'], 'shoulder_pan_joint', 2.0, 1.0),
    'silent': (PICK, 'shoulder_pan_joint', 1.2, 4.0),
    'near': (PICK, 'shoulder_lift_joint', -0.76, 1.5),   # 검증은 통과하는 정상 경로 (오탐 시험)
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('case', choices=list(CASES))
    a = ap.parse_args()
    tools = make_tools(SingleThreadedExecutor)
    beat = tools.create_publisher(Empty, '/safety_monitor/heartbeat', 10)
    beating = [True]
    tools.create_timer(0.1, lambda: beating[0] and beat.publish(Empty()))
    time.sleep(1.5)                                         # heartbeat가 먼저 닿게
    reset = tools.create_client(Trigger, '/safety_monitor/reset')
    reset.wait_for_service(timeout_sec=5.0)
    res = tools._wait(reset.call_async(Trigger.Request()), 3.0)
    print('reset:', res.message if res else 'no safety_monitor')
    start, joint, target, duration = CASES[a.case]
    d = max(abs(tools.joints[j] - v) for j, v in zip(JOINTS, start))
    tools._send(start, max(3.0, d / 0.3))                   # 시작 자세로 (천천히: 복구 모드 대비)
    time.sleep(1.0)
    beating[0] = a.case != 'silent'
    goal = list(start)
    goal[JOINTS.index(joint)] = target
    t = time.time()
    res = tools._send(goal, duration)                       # 검증 없이 바로
    print(f'{a.case}: result ok={res.get("ok")} error_code={res.get("error_code")} '
          f'after {time.time() - t:.2f} s, joints={res.get("joints_rad")}')
    tools.close()


if __name__ == '__main__':
    main()
