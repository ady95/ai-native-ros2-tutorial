"""
35장 계약 점검: 시뮬레이터가 공통 계약을 지키는지 6가지를 확인한다.

ros2 run multisim_ur contract_check            # mock (벽시계)
ros2 run multisim_ur contract_check --sim-time --out gz.json

C1 /clock 진행  C2 /joint_states 이름·주기  C3 제어기 활성·자원  C4 액션 서버
C5 TF base_link→tool0  C6 짧은 궤적 실행과 도달 오차
"""
import argparse
import json
import sys
import time

from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from multisim_ur.contract import (ACTION, BASE_FRAME, CONTROLLERS, GOAL_TOL, HOME,
                                  joint_error, JOINTS, make_trajectory, MIN_JOINT_STATE_HZ,
                                  rate_hz, TOOL_FRAME)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
import tf2_ros


class ContractCheck(Node):

    def __init__(self, sim_time):
        super().__init__('contract_check',
                         parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.clock_stamps, self.js_stamps, self.js = [], [], None
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.action = ActionClient(self, FollowJointTrajectory, ACTION)
        self.list_srv = self.create_client(ListControllers, '/controller_manager/list_controllers')

    def on_clock(self, msg):
        self.clock_stamps.append(msg.clock.sec + msg.clock.nanosec * 1e-9)

    def on_js(self, msg):
        self.js_stamps.append(time.monotonic())
        self.js = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None


def check(node, sim_time):
    res = {}
    node.spin_for(3.0)

    # C1 시간: 시뮬레이터 시간이 흐르는가 (mock은 벽시계라 건너뜀)
    if sim_time:
        c = node.clock_stamps
        ok = len(c) >= 2 and c[-1] > c[0]
        res['C1_clock'] = {'ok': ok, 'sim_s_in_3s': round(c[-1] - c[0], 2) if ok else 0.0}
    else:
        res['C1_clock'] = {'ok': True, 'note': 'wall clock'}

    # C2 관절 상태: 이름 6개가 모두 있고 충분히 자주 오는가
    hz = rate_hz(node.js_stamps)
    names = sorted(node.js.name) if node.js else []
    res['C2_joint_states'] = {'ok': names == sorted(JOINTS) and hz >= MIN_JOINT_STATE_HZ,
                              'hz': round(hz, 1), 'names': names}

    # C3 제어기: 두 제어기가 active이고, 궤적 제어기가 6개 관절의 position 명령을 쥐었는가
    out = {'ok': False}
    if node.list_srv.wait_for_service(timeout_sec=5.0):
        r = node.call(node.list_srv.call_async(ListControllers.Request()), 5.0)
        states = {c.name: c for c in (r.controller if r else [])}
        claimed = sorted(states['joint_trajectory_controller'].claimed_interfaces) \
            if 'joint_trajectory_controller' in states else []
        out = {'ok': all(n in states and states[n].state == 'active' for n in CONTROLLERS)
               and claimed == sorted(f'{j}/position' for j in JOINTS),
               'states': {n: c.state for n, c in states.items()}, 'claimed': len(claimed)}
    res['C3_controllers'] = out

    # C4 액션 서버
    res['C4_action'] = {'ok': node.action.wait_for_server(timeout_sec=10.0)}

    # C5 TF: 로봇 기준에서 공구 끝까지
    try:
        tf = node.tf_buffer.lookup_transform(BASE_FRAME, TOOL_FRAME, rclpy.time.Time())
        p = tf.transform.translation
        res['C5_tf'] = {'ok': True, 'tool0': [round(p.x, 3), round(p.y, 3), round(p.z, 3)]}
    except tf2_ros.TransformException as e:
        res['C5_tf'] = {'ok': False, 'error': str(e)}

    # C6 행동: home → 어깨를 0.3 rad 돌린 자세를 각 2초에 다녀오고 도달 오차를 잰다
    out = {'ok': False}
    if res['C4_action']['ok']:
        target = [HOME[0] + 0.3] + HOME[1:]
        goal = FollowJointTrajectory.Goal(trajectory=make_trajectory([HOME, target]))
        t0 = time.monotonic()
        handle = node.call(node.action.send_goal_async(goal), 10.0)
        if handle and handle.accepted:
            result = node.call(handle.get_result_async(), 60.0)
            node.spin_for(0.5)
            err = joint_error(node.js.name, node.js.position, target) if node.js else None
            code = result.result.error_code if result else None
            out = {'ok': code == 0 and err is not None and err < GOAL_TOL,
                   'error_code': code, 'final_err_rad': round(err, 4) if err is not None else None,
                   'wall_s': round(time.monotonic() - t0, 2)}
    res['C6_motion'] = out
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sim-time', action='store_true', help='시뮬레이터 시간(/clock)을 쓴다')
    ap.add_argument('--out', help='결과 JSON 파일')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = ContractCheck(args.sim_time)
    try:
        res = check(node, args.sim_time)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    for k, v in res.items():
        detail = {x: y for x, y in v.items() if x != 'ok'}
        print(f"{k:16s} {'OK' if v['ok'] else '불가'}  {json.dumps(detail, ensure_ascii=False)}")
    passed = all(v['ok'] for v in res.values())
    print(f"계약 점검: {sum(v['ok'] for v in res.values())}/{len(res)} 통과")
    if args.out:
        with open(args.out, 'w') as f:
            json.dump(res, f, ensure_ascii=False, indent=1)
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
