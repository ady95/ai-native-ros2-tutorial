#!/usr/bin/env python3
"""2단계 Nav2 기준 시나리오: TurtleBot3 sandbox에서 경유 목표 4개를 차례로 주행한다.

사전 실행: ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False [slam:=True]
사용법:   python3 nav2_check.py [--slam]
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener

START = (-2.0, -0.5)
EDGE_MARGIN_M = 0.5
GOALS = [(1.8, -0.45), (0.5, 1.7), (-1.0, 1.6), START]


def make_pose(nav, x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def main():
    slam = '--slam' in sys.argv
    rclpy.init()
    nav = BasicNavigator()
    state = {'amcl': None, 'odom_path': 0.0, 'odom_last': None}

    def on_amcl(msg):
        state['amcl'] = msg.pose.pose.position

    def on_odom(msg):
        p = msg.pose.pose.position
        if state['odom_last'] is not None:
            state['odom_path'] += math.dist((p.x, p.y), state['odom_last'])
        state['odom_last'] = (p.x, p.y)

    nav.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, 10)
    nav.create_subscription(Odometry, '/odom', on_odom, 10)
    state['map'] = None
    nav.create_subscription(OccupancyGrid, '/map', lambda m: state.update(map=m.info),
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav)

    result = {'mode': 'slam' if slam else 'amcl', 'goals': []}
    t0 = time.monotonic()
    if slam:
        nav.waitUntilNav2Active(localizer='slam_toolbox')
    else:
        nav.setInitialPose(make_pose(nav, *START))
        nav.waitUntilNav2Active()
    result['nav2_active_wall_s'] = round(time.monotonic() - t0, 1)

    # SLAM 모드의 map 원점은 로봇 출발 위치(월드 START)이므로, 월드 좌표 목표를 출발점 기준으로 옮긴다.
    # (AMCL 모드는 기존 지도 tb3_sandbox.yaml의 원점을 쓰므로 월드 좌표 그대로)
    goals = [(x - START[0], y - START[1]) for x, y in GOALS] if slam else GOALS

    def drive(gx, gy):
        nav.goToPose(make_pose(nav, gx, gy))
        recoveries, canceled, w = 0, False, time.monotonic()
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                recoveries = max(recoveries, fb.number_of_recoveries)
            if not canceled and time.monotonic() - w > 180:
                nav.cancelTask()
                canceled = True
        name = {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.CANCELED: 'CANCELED',
                TaskResult.FAILED: 'FAILED'}.get(nav.getResult(), 'UNKNOWN')
        return name, recoveries

    def edge_point(gx, gy):
        # SLAM 초기에는 지도가 LiDAR가 본 범위뿐이라, 그 밖의 목표는 플래너가
        # "Goal Coordinates ... was outside bounds"로 즉시 거부한다 → 지도 경계까지 먼저 간다.
        end = time.monotonic()
        while time.monotonic() - end < 1.0:
            rclpy.spin_once(nav, timeout_sec=0.05)
        info = state['map']
        if info is None:
            return None
        x0, y0 = info.origin.position.x, info.origin.position.y
        x1, y1 = x0 + info.width * info.resolution, y0 + info.height * info.resolution
        m = EDGE_MARGIN_M
        if x0 + m <= gx <= x1 - m and y0 + m <= gy <= y1 - m:
            return None
        return (round(min(max(gx, x0 + m), x1 - m), 2), round(min(max(gy, y0 + m), y1 - m), 2))

    for gx, gy in goals:
        path0 = state['odom_path']
        sim0 = nav.get_clock().now().nanoseconds / 1e9
        w0 = time.monotonic()
        entry = {'goal': [gx, gy]}
        via = edge_point(gx, gy) if slam else None
        if via:
            entry['via_map_edge'] = list(via)
            entry['via_result'], _ = drive(*via)
        entry['result'], recoveries = drive(gx, gy)
        entry.update({
            'sim_s': round(nav.get_clock().now().nanoseconds / 1e9 - sim0, 1),
            'wall_s': round(time.monotonic() - w0, 1),
            'odom_path_m': round(state['odom_path'] - path0, 2),
            'recoveries': recoveries,
        })
        # 최종 위치 오차: TF map→base_footprint (amcl_pose는 일정 거리 이동 시에만 갱신되어 늦을 수 있음)
        end = time.monotonic()
        while time.monotonic() - end < 1.0:
            rclpy.spin_once(nav, timeout_sec=0.05)
        try:
            tf = tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            t = tf.transform.translation
            entry['final_err_m'] = round(math.dist((t.x, t.y), (gx, gy)), 3)
        except Exception as e:  # noqa: BLE001
            entry['final_err_m'] = type(e).__name__
        if state['amcl'] is not None and not slam:
            entry['amcl_pose_err_m'] = round(
                math.dist((state['amcl'].x, state['amcl'].y), (gx, gy)), 3)
        result['goals'].append(entry)

    result['success'] = sum(g['result'] == 'SUCCEEDED' for g in result['goals'])
    result['total'] = len(goals)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
