#!/usr/bin/env python3
"""27-2: 같은 목표를 여러 방식으로 N번씩 계획만(plan_only) 해 보고 결과를 비교한다.

  A 관절 목표                 준비 자세 → 다른 관절값 (OMPL)
  B 자세 목표                 준비 자세의 tool0를 옆 20 cm·아래 15 cm로 (OMPL)
  C 자세 목표 + 경로 제약     B와 같고, 가는 동안 공구가 아래를 향하도록 (OMPL)
  D 자세 목표, Pilz PTP       관절 공간 보간 (무작위 표본 없음)
  E 자세 목표, Pilz LIN       공구 끝 직선 이동

사전 실행: ros2 launch <실습 저장소>/tutorials/01_common_robots/ur/ur_headless.launch.py
사용법:   python3 plan_goals.py [--n 10]
"""
import argparse
import json
import statistics

from moveit_basics.client import (BASE, MoveItClient, orientation_constraint, READY, shifted,
                                  TIP)
from moveit_msgs.msg import Constraints
import rclpy

OTHER = [0.8, -1.2, 1.3, -1.7, -1.571, 0.5]


def summarize(label, runs):
    ok = [r for r in runs if r['success']]
    errors = sorted({r['error'] for r in runs if not r['success']})
    walls = [r['wall_s'] for r in runs]
    s = {'label': label, 'success': f'{len(ok)}/{len(runs)}', 'errors': errors,
         'plan_wall_s_median': round(statistics.median(walls), 3),
         'plan_wall_s_max': max(walls),
         'planning_time_field': sorted({r['planning_time_field'] for r in runs})}
    if ok:
        durs = [r['traj_duration_s'] for r in ok]
        paths = [r['joint_path_rad'] for r in ok]
        s['traj_s_min_max'] = [min(durs), max(durs)]
        s['joint_path_rad_min_max'] = [min(paths), max(paths)]
    return s


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--n', type=int, default=10)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MoveItClient('plan_goals')
    out = {'ready': node.wait_ready(), 'cases': []}
    node.joint_goal(READY)                       # 모든 계획을 같은 출발 자세에서 시작
    start = node.ee_pose()
    target = shifted(start, dy=-0.20, dz=-0.15)
    keep_down = Constraints()
    keep_down.orientation_constraints.append(orientation_constraint(start, BASE, TIP, tol=0.1))

    cases = [
        ('A joint goal (OMPL)', lambda: node.joint_goal(OTHER, plan_only=True)),
        ('B pose goal (OMPL)', lambda: node.pose_goal(target, plan_only=True)),
        ('C pose goal + keep tool down (OMPL)',
         lambda: node.pose_goal(target, plan_only=True, path_constraints=keep_down,
                                planning_time=10.0)),
        ('D pose goal (Pilz PTP)',
         lambda: node.pose_goal(target, plan_only=True,
                                pipeline_id='pilz_industrial_motion_planner',
                                planner_id='PTP')),
        ('E pose goal (Pilz LIN)',
         lambda: node.pose_goal(target, plan_only=True,
                                pipeline_id='pilz_industrial_motion_planner',
                                planner_id='LIN')),
    ]
    for label, fn in cases:
        runs = [fn() for _ in range(args.n)]
        s = summarize(label, runs)
        out['cases'].append(s)
        print(json.dumps(s, ensure_ascii=False), flush=True)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
