#!/usr/bin/env python3
"""28-2: 계획 장면(Planning Scene)에 바닥과 벽을 넣고, 벽이 없을 때와 있을 때 같은 이동을 비교한다.

  1 계획 장면 확인   SRDF가 미리 꺼 둔 충돌 검사 쌍(허용 충돌 행렬) 수, 장면의 물체 목록
  2 바닥 추가        로봇 받침 아래 1.5 m × 1.5 m 판 (Gazebo의 지면과 같은 높이)
  3 A→B 자유 이동    벽 없이 N회 왕복
  4 A→B 벽 우회      A와 B 사이에 얇은 벽(0.25 × 0.02 × 0.25 m)을 세우고 N회 왕복

사전 실행: ros2 launch <실습 저장소>/tutorials/01_common_robots/ur/ur_headless.launch.py
사용법:   python3 avoid_wall.py [--n 5] [--gap 0.30]
"""
import argparse
import json

from moveit_basics.client import MoveItClient, READY, shifted
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import rclpy


def scene_info(node):
    cli = node.create_client(GetPlanningScene, '/get_planning_scene')
    cli.wait_for_service(timeout_sec=30)
    req = GetPlanningScene.Request()
    req.components.components = (PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
                                 | PlanningSceneComponents.WORLD_OBJECT_NAMES)
    scene = node.wait(cli.call_async(req)).scene
    acm = scene.allowed_collision_matrix
    n = len(acm.entry_names)
    allowed = sum(acm.entry_values[i].enabled[j]
                  for i in range(n) for j in range(i + 1, n))
    return {'acm_links': n, 'acm_pairs': n * (n - 1) // 2, 'acm_allowed_pairs': allowed,
            'world_objects': [o.id for o in scene.world.collision_objects]}


def round_trips(node, a, b, n, label):
    runs = []
    for i in range(n):
        for name, target in (('A->B', b), ('B->A', a)):
            r = node.pose_goal(target)
            runs.append({'leg': f'{label} {name} #{i + 1}', 'error': r['error'],
                         'traj_s': r['traj_duration_s'], 'joint_path_rad': r['joint_path_rad']})
            print(json.dumps(runs[-1], ensure_ascii=False), flush=True)
    return runs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--n', type=int, default=5)
    parser.add_argument('--gap', type=float, default=0.30)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MoveItClient('avoid_wall')
    out = {'ready': node.wait_ready()}
    out['scene_before'] = scene_info(node)
    print(json.dumps(out['scene_before'], ensure_ascii=False), flush=True)

    out['floor_added'] = node.add_box('floor', (1.5, 1.5, 0.02), (0.0, 0.0, -0.011))
    node.joint_goal(READY)
    ready = node.ee_pose()
    a = shifted(ready, dy=-args.gap, dz=-0.15)
    b = shifted(ready, dy=+args.gap, dz=-0.15)
    node.pose_goal(a)

    free = round_trips(node, a, b, args.n, 'free')
    out['wall_added'] = node.add_box('wall', (0.25, 0.02, 0.25),
                                     (a.position.x, ready.position.y, a.position.z))
    out['scene_with_wall'] = scene_info(node)
    walled = round_trips(node, a, b, args.n, 'wall')
    node.remove('wall')
    node.remove('floor')
    node.joint_goal(READY)

    def stats(runs):
        ok = [r for r in runs if r['error'] == 'SUCCESS']
        t = [r['traj_s'] for r in ok]
        return {'success': f'{len(ok)}/{len(runs)}',
                'traj_s_min_max': [min(t), max(t)] if t else None}

    out['free'], out['wall'] = stats(free), stats(walled)
    print(json.dumps({k: out[k] for k in ('free', 'wall', 'scene_with_wall')},
                     ensure_ascii=False), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
