"""26-3: Python에서 move_group을 불러 UR 팔을 움직인다.

순서: 준비 확인 → 관절 목표(준비 자세) → 자세 목표(아래로 15 cm, 옆으로 20 cm) → 관절 목표(복귀)

사전 실행: ros2 launch <실습 저장소>/tutorials/01_common_robots/ur/ur_headless.launch.py
사용법:   ros2 run moveit_basics hello_move_group [--no-wait]
  --no-wait  제어기·관절 상태를 기다리지 않고 move_group 액션 서버만 뜨면 바로 요청한다(함정 재현용)
"""
import argparse
import json
import time

from moveit_basics.client import JOINTS, MoveItClient, READY, shifted
import rclpy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-wait', action='store_true')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = MoveItClient('hello_move_group')
    out = {'steps': []}
    t0 = time.monotonic()
    if args.no_wait:
        node.move_cli.wait_for_server(timeout_sec=120)
        out['ready'] = {'move_group_s': round(time.monotonic() - t0, 1)}
        out['joints_known'] = sum(j in node.joints for j in JOINTS)
    else:
        out['ready'] = node.wait_ready()

    def log(label, res):
        res = {'label': label, **res}
        out['steps'].append(res)
        print(f"{label:<22} {res['error']:<26} 궤적 {res['traj_duration_s']} s, "
              f"요청~완료 {res['wall_s']} s", flush=True)

    log('joint: ready', node.joint_goal(READY))
    if not args.no_wait:
        out['joint_err_rad'] = round(node.joint_error(READY), 4)
        start = node.ee_pose()
        target = shifted(start, dy=-0.20, dz=-0.15)
        log('pose: down & side', node.pose_goal(target))
        reached = node.ee_pose().position
        out['pose_err_m'] = round(((reached.x - target.position.x) ** 2
                                   + (reached.y - target.position.y) ** 2
                                   + (reached.z - target.position.z) ** 2) ** 0.5, 4)
        log('joint: back to ready', node.joint_goal(READY))

    print(json.dumps(out, ensure_ascii=False, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
