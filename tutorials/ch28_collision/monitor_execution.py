#!/usr/bin/env python3
"""28-3: 궤적 실행을 지켜보고, 도중에 멈춘 뒤 다시 계획한다.

  1 실행 지켜보기  느린 관절 이동(속도 20 %)을 보내고, MoveGroup 피드백(진행 단계)과
                   제어기 상태 토픽(목표 대비 추종 오차)을 함께 기록한다
  2 도중 취소      같은 이동을 다시 보내고 1.0초 뒤 취소한다. 결과 코드와 멈춘 뒤 관절 속도를 본다
  3 다시 계획      멈춘 자리에서 준비 자세로 새로 계획·실행한다

사전 실행: ros2 launch <실습 저장소>/tutorials/01_common_robots/ur/ur_headless.launch.py
사용법:   python3 monitor_execution.py
"""
import json
import time

from control_msgs.msg import JointTrajectoryControllerState
from moveit_basics.client import GROUP, joint_constraints, MoveItClient, READY
from moveit_msgs.action import MoveGroup
import rclpy

OTHER = [0.8, -1.2, 1.3, -1.7, -1.571, 0.5]
STATE_TOPIC = '/scaled_joint_trajectory_controller/controller_state'


class Monitor(MoveItClient):
    def __init__(self):
        super().__init__('monitor_execution')
        self.phases = []            # (경과 시간, MoveGroup 피드백 상태)
        self.max_err = 0.0          # 실행 중 관절 추종 오차 최대값(rad)
        self.vel = []
        self.create_subscription(JointTrajectoryControllerState, STATE_TOPIC, self._on_state, 10)

    def _on_state(self, msg):
        if msg.error.positions:
            self.max_err = max(self.max_err, max(abs(e) for e in msg.error.positions))
        self.vel = list(msg.feedback.velocities)

    def send(self, values, velocity):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name, r.num_planning_attempts, r.allowed_planning_time = GROUP, 5, 5.0
        r.start_state.is_diff = True
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = velocity
        r.goal_constraints = [joint_constraints(values)]
        t0 = time.monotonic()
        self.phases = []

        def on_feedback(fb):
            state = fb.feedback.state
            if not self.phases or self.phases[-1][1] != state:
                self.phases.append((round(time.monotonic() - t0, 2), state))

        return self.wait(self.move_cli.send_goal_async(goal, feedback_callback=on_feedback)), t0


def main():
    rclpy.init()
    node = Monitor()
    out = {'ready': node.wait_ready()}
    node.joint_goal(READY)

    # 1. 끝까지 실행하며 지켜보기
    node.max_err = 0.0
    handle, t0 = node.send(OTHER, velocity=0.2)
    res = node.wait(handle.get_result_async(), timeout=120).result
    out['full'] = {'error_code': res.error_code.val, 'wall_s': round(time.monotonic() - t0, 2),
                   'phases': node.phases, 'max_tracking_err_rad': round(node.max_err, 4),
                   'final_joint_err_rad': round(node.joint_error(OTHER), 4)}
    print(json.dumps(out['full'], ensure_ascii=False), flush=True)
    node.joint_goal(READY)

    # 2. 도중 취소
    handle, t0 = node.send(OTHER, velocity=0.2)
    while time.monotonic() - t0 < 1.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    cancel = node.wait(handle.cancel_goal_async())
    res = node.wait(handle.get_result_async(), timeout=60).result
    node.settle(1.0)
    out['cancel'] = {'cancel_return_code': cancel.return_code,
                     'result_error_code': res.error_code.val,
                     'phases': node.phases,
                     'stopped_at': [round(node.joints[j], 3) for j in sorted(node.joints)],
                     'max_abs_velocity_after_1s': round(max(abs(v) for v in node.vel), 4)
                     if node.vel else None,
                     'remaining_to_goal_rad': round(node.joint_error(OTHER), 3)}
    print(json.dumps(out['cancel'], ensure_ascii=False), flush=True)

    # 3. 멈춘 자리에서 다시 계획
    r = node.joint_goal(READY)
    out['replan'] = {'error': r['error'], 'traj_s': r['traj_duration_s'],
                     'joint_err_rad': round(node.joint_error(READY), 4)}
    print(json.dumps(out['replan'], ensure_ascii=False), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
