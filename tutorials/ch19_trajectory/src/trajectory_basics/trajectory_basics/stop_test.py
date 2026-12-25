"""빠른 궤적을 도중에 멈추고(취소 또는 경로 허용 오차) 실제 정지 과정을 기록한다.

trigger
  cancel    : A → B 구간 가운데에서 취소
  tolerance : 경로 허용 오차 0.02 rad로 보내 제어기가 중단하게 함
"""
import csv
import json
import math

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance, JointTrajectoryControllerState
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from trajectory_basics.stop_metrics import find_switch, lag_seconds, stop_metrics
from trajectory_basics.waypoints import DEFAULT_PLAN, HOME, scale_plan, UR_JOINTS
from trajectory_msgs.msg import JointTrajectoryPoint

SCALE = 0.3                             # 12 s 궤적을 3.6 s로: shoulder_pan 1.33 rad/s
CTRL = '/joint_trajectory_controller'
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_CANCELED: 'CANCELED',
          GoalStatus.STATUS_ABORTED: 'ABORTED'}


class StopTest(Node):
    def __init__(self):
        super().__init__('stop_test')
        self.declare_parameter('trigger', 'cancel')
        self.declare_parameter('trials', 5)
        self.declare_parameter('path_tolerance', 0.02)
        self.declare_parameter('trace_dir', '')
        self.client = ActionClient(self, FollowJointTrajectory, f'{CTRL}/follow_joint_trajectory')
        self.states = []
        self.create_subscription(JointTrajectoryControllerState, f'{CTRL}/controller_state',
                                 self.on_state, 2000)

    def on_state(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.states and t <= self.states[-1][0]:
            return                                      # 같은 시각의 중복 표본은 버린다
        order = [m.joint_names.index(n) for n in UR_JOINTS]
        self.states.append((t,
                            [m.reference.positions[i] for i in order],
                            [m.feedback.positions[i] for i in order],
                            [m.feedback.velocities[i] for i in order]))

    def spin_for(self, seconds):
        """시뮬레이션 시간으로 기다린다."""
        while not self.states:
            rclpy.spin_once(self, timeout_sec=0.1)
        end = self.states[-1][0] + seconds
        while self.states[-1][0] < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def send(self, plan, tol=0.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(UR_JOINTS)
        for q, t in plan:
            goal.trajectory.points.append(JointTrajectoryPoint(
                positions=list(q), time_from_start=Duration(seconds=t).to_msg()))
        if tol > 0.0:
            goal.path_tolerance = [JointTolerance(name=n, position=tol) for n in UR_JOINTS]
        return self.wait(self.client.send_goal_async(goal))

    def trial(self, trigger, index):
        self.wait(self.send([(HOME, 3.0)]).get_result_async())
        self.spin_for(0.5)
        plan = scale_plan(DEFAULT_PLAN, SCALE)
        (qa, ta), (qb, tb) = plan[1], plan[2]
        speed = (qb[0] - qa[0]) / (tb - ta)
        self.states.clear()
        tol = self.get_parameter('path_tolerance').value if trigger == 'tolerance' else 0.0
        handle = self.send(plan, tol)
        result = handle.get_result_async()
        sent = None
        if trigger == 'cancel':
            # 보내는 순간의 목표 위치가 A와 B의 가운데를 지나면 취소한다
            mid = (qa[0] + qb[0]) / 2
            self.spin_for(ta + 0.1)
            while self.states[-1][1][0] > mid:
                rclpy.spin_once(self, timeout_sec=0.1)
            sent = self.states[-1][0]
            self.wait(handle.cancel_goal_async())
        res = self.wait(result)
        self.spin_for(1.5)
        pan = [(t, r[0], p[0], v[0]) for t, r, p, v in self.states]
        # 목표가 등속(A → B)에 들어선 첫 표본부터 본다
        start = next(i for i in range(1, len(pan)) if pan[i][1] < pan[i - 1][1] - 1e-9
                     and abs((pan[i][1] - pan[i - 1][1]) / (pan[i][0] - pan[i - 1][0])
                             - speed) < 0.02 * abs(speed))
        seg = pan[start:]
        k = find_switch(seg, speed)
        if k is None or k < 2 or res.status == GoalStatus.STATUS_SUCCEEDED:
            return {'trigger': trigger, 'trial': index, 'status': STATUS.get(res.status),
                    'note': '도중에 멈추지 않음'}
        out = {'trigger': trigger, 'trial': index, 'status': STATUS.get(res.status, res.status),
               'error_code': res.result.error_code, 'sample_hz': round(
                   (len(pan) - 1) / (pan[-1][0] - pan[0][0]), 1)}
        if sent is not None:
            out['request_to_switch_ms'] = round((seg[k][0] - sent) * 1000, 1)
            out['lag_ms'] = round(lag_seconds(seg[k // 2:k], speed) * 1000, 2)
        out.update({n: round(v, 4) for n, v in stop_metrics(seg, k).items()})
        out['travel_deg'] = round(math.degrees(out['travel']), 2)
        folder = self.get_parameter('trace_dir').value
        if folder:
            with open(f'{folder}/{trigger}_{index}.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['t_from_switch'] + [f'{a}_{n}' for a in ('ref', 'pos', 'vel')
                                                for n in UR_JOINTS])
                for t, r, p, v in self.states:
                    if -0.2 <= t - seg[k][0] <= 1.0:
                        w.writerow([round(t - seg[k][0], 4)] + [round(x, 6) for x in r + p + v])
        return out


def main():
    rclpy.init()
    node = StopTest()
    node.client.wait_for_server()
    trigger = node.get_parameter('trigger').value
    for i in range(1, node.get_parameter('trials').value + 1):
        print(json.dumps(node.trial(trigger, i), ensure_ascii=False), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
