#!/usr/bin/env python3
"""27-3: 계획 실패를 일부러 만들고, 역기구학(IK) 단계와 계획 단계를 나눠 원인을 찾는다.

  1 손이 닿지 않는 목표       base_link에서 1.2 m (UR5e 도달 거리 약 0.85 m)
  2 벽 옆 목표, 간격 0.25 m   목표 자세 근처에 얇은 벽. IK 해에 따라 손목이 벽과 겹친다
  3 벽 옆 목표, 간격 0.30 m   같은 벽, 목표만 5 cm 더 멀리

각 경우마다 /compute_ik를 충돌 무시·충돌 고려로 각각 10번 풀고(시드가 무작위라 해가 달라진다),
같은 목표로 MoveGroup 계획(plan_only)을 N번 요청해 오류 코드를 센다.

사전 실행: ros2 launch <실습 저장소>/tutorials/01_common_robots/ur/ur_headless.launch.py
사용법:   python3 diagnose.py [--n 10]
"""
import argparse
from collections import Counter
import json

from geometry_msgs.msg import Pose
from moveit_basics.client import MoveItClient, READY, shifted
import rclpy


def ik_stats(node, pose, avoid, n=10):
    results = [node.compute_ik(pose, avoid_collisions=avoid) for _ in range(n)]
    return dict(Counter(err for err, _ in results))


def plan_stats(node, pose, n):
    runs = [node.pose_goal(pose, plan_only=True) for _ in range(n)]
    return {'codes': dict(Counter(r['error'] for r in runs)),
            'wall_s_max': max(r['wall_s'] for r in runs)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--n', type=int, default=10)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MoveItClient('diagnose')
    out = {'ready': node.wait_ready(), 'cases': []}
    node.joint_goal(READY)
    ready = node.ee_pose()

    # 1. 닿지 않는 목표
    far = Pose()
    far.position.x, far.position.y, far.position.z = 1.2, 0.0, 0.3
    far.orientation = ready.orientation
    out['cases'].append({'case': '1 unreachable (x=1.2 m)',
                         'ik_ignore_collision': ik_stats(node, far, False),
                         'plan': plan_stats(node, far, args.n)})
    print(json.dumps(out['cases'][-1], ensure_ascii=False), flush=True)

    # 2·3. 벽 옆 목표: 28장 장애물 회피 시나리오와 같은 배치
    for gap in (0.25, 0.30):
        a = shifted(ready, dy=-gap, dz=-0.15)
        b = shifted(ready, dy=+gap, dz=-0.15)
        node.remove('wall')
        node.pose_goal(a)                       # A로 실제로 이동해 출발 자세를 맞춘다
        node.add_box('wall', (0.25, 0.02, 0.25), (a.position.x, ready.position.y, a.position.z))
        case = {'case': f'wall, goal B at y=+{gap} m',
                'ik_ignore_collision': ik_stats(node, b, False),
                'ik_avoid_collision': ik_stats(node, b, True),
                'plan': plan_stats(node, b, args.n)}
        out['cases'].append(case)
        print(json.dumps(case, ensure_ascii=False), flush=True)
        node.remove('wall')
        node.joint_goal(READY)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
