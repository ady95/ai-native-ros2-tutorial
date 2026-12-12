"""Nav2에 목표를 차례로 보내고, 목표마다 결과·시간·경로 길이·도착 오차를 JSON으로 낸다.

사전 실행: run_nav2.sh가 TurtleBot3 Gazebo와 Nav2를 띄운다.
사용법:   ros2 run nav_lab nav_goals --ros-args -p use_sim_time:=true -p goals_file:=<goals.yaml>
"""
import json
import math
import time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from tf2_ros import Buffer, TransformListener

from nav_lab.goals import load_goals, yaw_to_quat

RESULT_NAMES = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.CANCELED: 'CANCELED',
                TaskResult.FAILED: 'FAILED'}


def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = yaw_to_quat(yaw_deg)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator()
    goals_file = nav.declare_parameter('goals_file', '').value
    timeout_s = nav.declare_parameter('goal_timeout', 120.0).value
    bt_xml = nav.declare_parameter('behavior_tree', '').value
    initial, goals = load_goals(goals_file)

    state = {'amcl': None, 'path': 0.0, 'last': None}

    def on_amcl(msg):
        state['amcl'] = msg.pose.pose.position

    def on_odom(msg):
        p = msg.pose.pose.position
        if state['last'] is not None:
            state['path'] += math.dist((p.x, p.y), state['last'])
        state['last'] = (p.x, p.y)

    nav.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', on_amcl, 10)
    nav.create_subscription(Odometry, 'odom', on_odom, 10)
    tf = Buffer()
    TransformListener(tf, nav)

    out = {'goals': []}
    t0 = time.monotonic()
    if initial:
        nav.setInitialPose(make_pose(nav, initial['x'], initial['y'], initial.get('yaw', 0.0)))
    nav.waitUntilNav2Active()
    out['nav2_active_wall_s'] = round(time.monotonic() - t0, 1)

    for g in goals:
        path0, sim0 = state['path'], nav.get_clock().now().nanoseconds / 1e9
        nav.goToPose(make_pose(nav, g['x'], g['y'], g['yaw']), behavior_tree=bt_xml)
        recoveries, canceled = 0, False
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                recoveries = max(recoveries, fb.number_of_recoveries)
            if not canceled and nav.get_clock().now().nanoseconds / 1e9 - sim0 > timeout_s:
                nav.cancelTask()
                canceled = True
        entry = {'name': g['name'], 'goal': [g['x'], g['y']],
                 'result': RESULT_NAMES.get(nav.getResult(), 'UNKNOWN'),
                 'sim_s': round(nav.get_clock().now().nanoseconds / 1e9 - sim0, 1),
                 'path_m': round(state['path'] - path0, 2), 'recoveries': recoveries}
        res = nav.result_future.result().result if nav.result_future else None
        if res is not None and getattr(res, 'error_code', 0):
            entry['error_code'] = res.error_code
        # 도착 오차는 TF(map → base_footprint)로 잰다. amcl_pose는 일정 거리·각도를 움직여야 갱신된다
        end = time.monotonic()
        while time.monotonic() - end < 1.0:
            rclpy.spin_once(nav, timeout_sec=0.05)
        try:
            t = tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform.translation
            entry['final_err_m'] = round(math.dist((t.x, t.y), (g['x'], g['y'])), 3)
        except Exception as e:  # noqa: BLE001
            entry['final_err_m'] = type(e).__name__
        if state['amcl'] is not None:
            entry['amcl_pose_err_m'] = round(
                math.dist((state['amcl'].x, state['amcl'].y), (g['x'], g['y'])), 3)
        out['goals'].append(entry)
        nav.get_logger().info(json.dumps(entry, ensure_ascii=False))

    out['success'] = sum(e['result'] == 'SUCCEEDED' for e in out['goals'])
    out['total'] = len(goals)
    print(json.dumps(out, ensure_ascii=False))
    nav.destroy_node()
    rclpy.try_shutdown()
