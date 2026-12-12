"""Nav2로 순찰 경로를 여러 바퀴 돌고, 끝나면 home으로 돌아온다. 방문 기록을 JSON으로 낸다.

사용법: ros2 run patrol_mission patrol --ros-args -p use_sim_time:=true \
          -p route_file:=<patrol.yaml> -p rounds:=2 [-p behavior_tree:=<xml>]
"""
import json
import math
import time

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy

from patrol_mission.mission import load_route, Mission


def make_pose(nav, p):
    m = PoseStamped()
    m.header.frame_id = 'map'
    m.header.stamp = nav.get_clock().now().to_msg()
    m.pose.position.x, m.pose.position.y = float(p['x']), float(p['y'])
    h = math.radians(p['yaw']) / 2
    m.pose.orientation.z, m.pose.orientation.w = math.sin(h), math.cos(h)
    return m


def go(nav, target, bt_xml, timeout_s):
    """목표 하나를 주행하고 (결과 이름, 걸린 시뮬레이션 시간, 복구 횟수)를 돌려준다."""
    t0 = nav.get_clock().now().nanoseconds / 1e9
    nav.goToPose(make_pose(nav, target), behavior_tree=bt_xml)
    recoveries, canceled = 0, False
    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            recoveries = max(recoveries, fb.number_of_recoveries)
        if not canceled and nav.get_clock().now().nanoseconds / 1e9 - t0 > timeout_s:
            nav.cancelTask()
            canceled = True
    name = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.CANCELED: 'CANCELED',
            TaskResult.FAILED: 'FAILED'}.get(nav.getResult(), 'UNKNOWN')
    return name, round(nav.get_clock().now().nanoseconds / 1e9 - t0, 1), recoveries


def main():
    rclpy.init()
    nav = BasicNavigator()
    route_file = nav.declare_parameter('route_file', '').value
    rounds = nav.declare_parameter('rounds', 1).value
    bt_xml = nav.declare_parameter('behavior_tree', '').value
    timeout_s = nav.declare_parameter('goal_timeout', 120.0).value
    max_fail = nav.declare_parameter('max_consecutive_failures', 2).value
    home, waypoints = load_route(route_file)

    nav.setInitialPose(make_pose(nav, home))
    t0 = time.monotonic()
    nav.waitUntilNav2Active()
    out = {'nav2_active_wall_s': round(time.monotonic() - t0, 1),
           'behavior_tree': bt_xml or 'default', 'visits': []}

    mission = Mission(waypoints, rounds, max_fail)
    while (target := mission.next_target()) is not None:
        result, sim_s, rec = go(nav, target, bt_xml, timeout_s)
        visit = {'round': mission.round + 1, 'name': target['name'], 'result': result,
                 'sim_s': sim_s, 'recoveries': rec}
        out['visits'].append(visit)
        nav.get_logger().info(json.dumps(visit, ensure_ascii=False))
        mission.report(result == 'SUCCEEDED')

    result, sim_s, rec = go(nav, home, bt_xml, timeout_s)
    out['home'] = {'result': result, 'sim_s': sim_s}
    out['aborted'] = mission.aborted
    out['succeeded'] = sum(v['result'] == 'SUCCEEDED' for v in out['visits'])
    out['total_sim_s'] = round(sum(v['sim_s'] for v in out['visits']) + sim_s, 1)
    print(json.dumps(out, ensure_ascii=False))
    nav.destroy_node()
    rclpy.try_shutdown()
