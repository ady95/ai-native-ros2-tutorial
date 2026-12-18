"""41장 순찰 임무: 목표를 차례로 보내고 결과를 JSON 한 줄로 낸다.

24장 nav_goals와 같은 목표 파일을 쓰되, 시작을 더 단단하게 했다.
- 초기 위치를 한 번만 보내면 AMCL이 구독하기 전에 보낸 것은 버려져 끝없이 기다릴 수 있다(41장 실측).
  /amcl_pose가 올 때까지 2 s마다 다시 보낸다
- init_timeout(기본 90 s) 안에 /amcl_pose가 안 오면 그 사실을 결과에 남기고 끝낸다.
  LiDAR가 Nav2에 안 들어가는 장애에서도 기록이 남게 하기 위해서다
- BasicNavigator의 활성화 대기(waitUntilNav2Active)는 쓰지 않는다. 내부의 get_state 서비스
  호출이 응답을 시간 제한 없이 기다리다 멈춘 적이 있다(41장 실측, AMCL은 이미 활성).
  대신 목표가 거절되면 1 s 뒤 다시 보낸다
"""
import json
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_lab.goals import load_goals, yaw_to_quat
import rclpy

RESULT_NAMES = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.CANCELED: 'CANCELED',
                TaskResult.FAILED: 'FAILED'}


def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = yaw_to_quat(yaw_deg)
    return p


def localize(nav, initial, timeout_s):
    """/amcl_pose가 올 때까지 초기 위치를 2 s마다 보낸다(활성화 전 것은 AMCL이 무시한다)."""
    got = []
    nav.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                            lambda msg: got.append(msg), 10)
    t0, last = time.monotonic(), -10.0
    while not got and time.monotonic() - t0 < timeout_s:
        if time.monotonic() - last >= 2.0:
            nav.setInitialPose(make_pose(nav, initial['x'], initial['y'], initial.get('yaw', 0.0)))
            last = time.monotonic()
        rclpy.spin_once(nav, timeout_sec=0.1)
    return bool(got)


def main():
    rclpy.init()
    nav = BasicNavigator()
    goals_file = nav.declare_parameter('goals_file', '').value
    goal_timeout = nav.declare_parameter('goal_timeout', 120.0).value
    init_timeout = nav.declare_parameter('init_timeout', 90.0).value
    initial, goals = load_goals(goals_file)
    out = {'goals': [], 'total': len(goals), 'success': 0}
    t0 = time.monotonic()
    if not localize(nav, initial, init_timeout):
        out['error'] = f'no /amcl_pose within {init_timeout:.0f} s after initial pose'
        print(json.dumps(out, ensure_ascii=False))
        return
    out['localized_wall_s'] = round(time.monotonic() - t0, 1)
    for g in goals:
        sim0 = nav.get_clock().now().nanoseconds / 1e9
        for _ in range(60):          # bt_navigator가 아직 활성화 전이면 목표를 거절한다
            if nav.goToPose(make_pose(nav, g['x'], g['y'], g['yaw'])):
                break
            time.sleep(1.0)
        canceled = False
        while not nav.isTaskComplete():
            if not canceled and nav.get_clock().now().nanoseconds / 1e9 - sim0 > goal_timeout:
                nav.cancelTask()
                canceled = True
        entry = {'name': g['name'], 'result': RESULT_NAMES.get(nav.getResult(), 'UNKNOWN'),
                 'sim_s': round(nav.get_clock().now().nanoseconds / 1e9 - sim0, 1)}
        res = nav.result_future.result().result if nav.result_future else None
        if res is not None and getattr(res, 'error_code', 0):
            entry['error_code'] = res.error_code
        out['goals'].append(entry)
        nav.get_logger().info(json.dumps(entry, ensure_ascii=False))
    out['success'] = sum(e['result'] == 'SUCCEEDED' for e in out['goals'])
    print(json.dumps(out, ensure_ascii=False))
    nav.destroy_node()
    rclpy.try_shutdown()
