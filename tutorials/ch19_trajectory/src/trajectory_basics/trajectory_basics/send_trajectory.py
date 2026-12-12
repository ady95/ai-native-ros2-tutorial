"""UR joint_trajectory_controller에 FollowJointTrajectory 액션을 보내고 결과를 기록한다.

mode
  normal      : 기본 경유점(HOME → A → B → HOME)
  fast        : 같은 경로를 speed배 빠르게(scale 파라미터)
  wrong_joint : 관절 이름 하나를 틀리게
  partial     : 관절 3개만 보내기
"""
import json
import math
import time

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from control_msgs.msg import JointTrajectoryControllerState
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_basics.waypoints import (DEFAULT_PLAN, error_name, ErrorTracker,
                                         peak_joint_speed, scale_plan, UR_JOINTS)
from trajectory_msgs.msg import JointTrajectoryPoint


class Sender(Node):
    def __init__(self):
        super().__init__('send_trajectory')
        self.declare_parameter('controller', 'joint_trajectory_controller')
        self.declare_parameter('mode', 'normal')
        self.declare_parameter('scale', 1.0)
        self.declare_parameter('path_tolerance', 0.0)   # 0이면 제어기 기본값 사용
        ctrl = self.get_parameter('controller').value
        self.client = ActionClient(self, FollowJointTrajectory,
                                   f'/{ctrl}/follow_joint_trajectory')
        self.tracker = ErrorTracker(len(UR_JOINTS))
        self.tracking = False
        self.current = None
        self.create_subscription(JointTrajectoryControllerState, f'/{ctrl}/controller_state',
                                 self.on_state, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)

    def on_state(self, msg):
        if self.tracking:
            self.tracker.add(msg.error.positions)

    def on_joints(self, msg):
        if all(n in msg.name for n in UR_JOINTS):
            self.current = [msg.position[msg.name.index(n)] for n in UR_JOINTS]

    def build_goal(self):
        mode = self.get_parameter('mode').value
        plan = scale_plan(DEFAULT_PLAN, self.get_parameter('scale').value)
        joints = list(UR_JOINTS)
        goal = FollowJointTrajectory.Goal()
        if mode == 'wrong_joint':
            joints[2] = 'elbow'                      # 올바른 이름은 elbow_joint
        if mode == 'partial':
            joints = joints[:3]
        goal.trajectory.joint_names = joints
        for q, t in plan:
            p = JointTrajectoryPoint()
            p.positions = [float(a) for a in q[:len(joints)]]
            p.time_from_start = Duration(seconds=t).to_msg()
            goal.trajectory.points.append(p)
        tol = self.get_parameter('path_tolerance').value
        if tol > 0.0:
            goal.path_tolerance = [JointTolerance(name=n, position=tol) for n in joints]
        return goal, plan

    def run(self):
        while self.current is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.client.wait_for_server(timeout_sec=30.0):
            return {'error': '액션 서버 없음'}
        goal, plan = self.build_goal()
        out = {'mode': self.get_parameter('mode').value,
               'planned_duration_s': plan[-1][1],
               'peak_joint_speed_rad_s': round(peak_joint_speed(plan, self.current), 3)}
        t_send = time.monotonic()
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        out['accepted'] = handle.accepted
        if not handle.accepted:
            return out
        self.tracking = True
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        self.tracking = False
        result = res_fut.result().result
        out['result'] = error_name(result.error_code)
        out['error_string'] = result.error_string
        out['wall_duration_s'] = round(time.monotonic() - t_send, 2)
        worst = self.tracker.worst()
        out['max_tracking_error_deg'] = None if worst is None else round(math.degrees(worst), 3)
        out['per_joint_max_error_deg'] = [round(math.degrees(e), 3) for e in self.tracker.max_abs]
        # 끝난 직후와 2 s 뒤의 최종 위치 오차(관절별, 도)
        for label, wait in (('final_error_deg', 0.1), ('final_error_after_2s_deg', 2.0)):
            end = time.monotonic() + wait
            while time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            out[label] = [round(math.degrees(a - b), 3) for a, b in zip(self.current, plan[-1][0])]
        return out


def main():
    rclpy.init()
    node = Sender()
    print(json.dumps(node.run(), ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
