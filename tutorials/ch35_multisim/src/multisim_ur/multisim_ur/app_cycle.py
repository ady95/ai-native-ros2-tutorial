"""
35장 애플리케이션: 집기-놓기 관절 경로를 N회 반복한다. 시뮬레이터를 모른다.

ros2 run multisim_ur app_cycle --cycles 3 --sim-time --out gz_app.json

재는 것: 성공 횟수, 한 주기의 시뮬레이터 시간·벽시계 시간(→ 실시간 배율),
실행 중 최대 추종 오차(액션 피드백), 끝 자세 도달 오차.
"""
import argparse
import json
import time

from control_msgs.action import FollowJointTrajectory
from multisim_ur.contract import ACTION, HOME, joint_error, make_trajectory, PICK_PLACE
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState


class PickPlaceApp(Node):

    def __init__(self, sim_time):
        super().__init__('pick_place_app',
                         parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.js = None
        self.max_err = 0.0
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.client = ActionClient(self, FollowJointTrajectory, ACTION)

    def on_js(self, msg):
        self.js = msg

    def on_feedback(self, fb):
        err = max((abs(e) for e in fb.feedback.error.positions), default=0.0)
        self.max_err = max(self.max_err, err)

    def run(self, points, seg_time):
        """궤적 하나를 보내고 끝날 때까지 기다린다."""
        self.max_err = 0.0
        goal = FollowJointTrajectory.Goal(trajectory=make_trajectory(points, seg_time))
        sim0, wall0 = self.get_clock().now(), time.monotonic()
        f = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, f, timeout_sec=10.0)
        if not f.done() or not f.result().accepted:
            return {'ok': False, 'reason': 'goal rejected'}
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r, timeout_sec=seg_time * len(points) * 20 + 30)
        wall = time.monotonic() - wall0
        sim = (self.get_clock().now() - sim0).nanoseconds * 1e-9
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)
        code = r.result().result.error_code if r.done() else None
        err = joint_error(self.js.name, self.js.position, points[-1]) if self.js else None
        return {'ok': code == 0, 'error_code': code, 'sim_s': round(sim, 2),
                'wall_s': round(wall, 2), 'rtf': round(sim / wall, 3) if wall > 0 else None,
                'max_track_err_rad': round(self.max_err, 4),
                'final_err_rad': round(err, 4) if err is not None else None}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cycles', type=int, default=3)
    ap.add_argument('--seg-time', type=float, default=2.0, help='경유점 사이 시간(초)')
    ap.add_argument('--sim-time', action='store_true')
    ap.add_argument('--out')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    app = PickPlaceApp(args.sim_time)
    if not app.client.wait_for_server(timeout_sec=30.0):
        raise SystemExit('액션 서버가 없습니다: ' + ACTION)
    app.run([HOME], 2.0)   # 시작 자세 맞추기
    cycles = []
    for i in range(args.cycles):
        r = app.run(PICK_PLACE, args.seg_time)
        cycles.append(r)
        print(f'주기 {i + 1}: {json.dumps(r, ensure_ascii=False)}', flush=True)
    app.destroy_node()
    rclpy.shutdown()
    ok = sum(c['ok'] for c in cycles)
    print(f'성공 {ok}/{len(cycles)}')
    if args.out:
        with open(args.out, 'w') as f:
            json.dump(cycles, f, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
