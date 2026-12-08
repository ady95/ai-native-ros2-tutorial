#!/usr/bin/env python3
"""UR + 흡착 그리퍼 Pick-and-Place 점검.

순서: 준비 자세 → 물체 위 → 수직 하강(직선) → 흡착 → 상승 → 목표 위 → 하강 → 해제 → 상승 → 준비 자세
결과: 단계별 성공·시간, Gazebo에서 읽은 물체 최종 위치의 오차와 기울기를 JSON으로 출력한다.

사전 실행: ros2 launch ./pick_place.launch.py
사용법:   python3 pick_place_check.py
"""
import json
import math
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, OrientationConstraint, PlanningScene,
                             PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformListener

GROUP, BASE, TCP = 'ur_manipulator', 'base_link', 'tool0'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
READY = [0.0, -1.571, 1.571, -1.571, -1.571, 0.0]   # 공구가 아래를 향하는 자세
CUP_LEN = 0.05          # tool0 → 흡착컵 끝 (ur_suction.urdf.xacro와 같게)
BOX = 0.05              # 물체 한 변
PICK_XY = (0.45, -0.25)
PLACE_XY = (0.45, 0.25)
APPROACH = 0.10         # 물체 위 접근 높이(컵 끝 기준)
GRASP_GAP = 0.002       # 흡착 직전 컵 끝과 물체 윗면 사이
RELEASE_GAP = 0.005     # 내려놓을 때 물체 바닥과 지면 사이
PLAN_RETRIES = 3


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place_check', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.move_cli = ActionClient(self, MoveGroup, '/move_action')
        self.exec_cli = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.cart_cli = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.scene_cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.attach_pub = self.create_publisher(Empty, '/gripper/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/gripper/detach', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joints, self.box = {}, None
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.create_subscription(Odometry, '/pick_box/pose',
                                 lambda m: setattr(self, 'box', m.pose.pose), 10)

    # ---------- 공통 ----------
    def wait(self, fut, timeout=60.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def settle(self, sec=0.5):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def tcp_pose(self):
        t = self.tf_buffer.lookup_transform(BASE, TCP, rclpy.time.Time()).transform
        p = Pose()
        p.position.x, p.position.y, p.position.z = t.translation.x, t.translation.y, t.translation.z
        p.orientation = t.rotation
        return p

    def box_state(self):
        self.settle(0.3)
        b = self.box
        q = b.orientation
        # 물체 z축과 세계 z축 사이 각도 = 기울기
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x * q.x + q.y * q.y)))))
        return {'xyz': [round(b.position.x, 4), round(b.position.y, 4),
                        round(b.position.z, 4)], 'tilt_deg': round(tilt, 2)}

    def scene(self, scene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        return self.wait(self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))).success

    # ---------- 동작 ----------
    def _send_move(self, constraints):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name, r.num_planning_attempts, r.allowed_planning_time = GROUP, 5, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 0.5
        r.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.replan, goal.planning_options.replan_attempts = True, 3
        for attempt in range(1, PLAN_RETRIES + 1):
            handle = self.wait(self.move_cli.send_goal_async(goal))
            res = self.wait(handle.get_result_async(), timeout=120).result
            if res.error_code.val not in (99999, -1):
                break
        return res.error_code.val, attempt

    def move_joints(self, values):
        c = Constraints()
        for n, v in zip(JOINTS, values):
            c.joint_constraints.append(JointConstraint(
                joint_name=n, position=v, tolerance_above=0.001, tolerance_below=0.001, weight=1.0))
        return self._send_move(c)

    def move_pose(self, pose):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id, pc.link_name, pc.weight = BASE, TCP, 1.0
        pc.constraint_region.primitives.append(
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.003]))
        pc.constraint_region.primitive_poses.append(pose)
        oc = OrientationConstraint()
        oc.header.frame_id, oc.link_name, oc.weight = BASE, TCP, 1.0
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = 0.01
        oc.absolute_z_axis_tolerance = 0.01
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        return self._send_move(c)

    def move_straight(self, pose, avoid_collisions=True):
        """현재 위치에서 pose까지 직선(Cartesian) 이동. 반환: (MoveItErrorCode, 직선 경로 비율)"""
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE
        req.start_state.is_diff = True
        req.group_name, req.link_name = GROUP, TCP
        req.waypoints = [pose]
        req.max_step = 0.005
        req.avoid_collisions = avoid_collisions
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2
        res = self.wait(self.cart_cli.call_async(req))
        if res.fraction < 0.99:
            return res.error_code.val, round(res.fraction, 3)
        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        handle = self.wait(self.exec_cli.send_goal_async(goal))
        r = self.wait(handle.get_result_async(), timeout=120).result
        return r.error_code.val, round(res.fraction, 3)

    def suction(self, on):
        (self.attach_pub if on else self.detach_pub).publish(Empty())
        self.settle(0.5)


def tcp_at(ref, x, y, tip_z):
    """컵 끝이 (x, y, tip_z)에 오도록 하는 tool0 자세 (공구가 아래를 향하므로 tool0는 CUP_LEN 위)."""
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, tip_z + CUP_LEN
    p.orientation = ref.orientation
    return p


def wait_ready(n, out):
    """MoveIt·제어기·관절 상태·물체 위치가 모두 준비될 때까지 기다린다."""
    t0 = time.monotonic()
    n.move_cli.wait_for_server(timeout_sec=120)
    n.exec_cli.wait_for_server(timeout_sec=60)
    n.cart_cli.wait_for_service(timeout_sec=60)
    n.scene_cli.wait_for_service(timeout_sec=60)
    ActionClient(n, FollowJointTrajectory,
                 '/scaled_joint_trajectory_controller/follow_joint_trajectory').wait_for_server(
                     timeout_sec=120)
    while (not all(j in n.joints for j in JOINTS) or n.box is None) and time.monotonic() - t0 < 120:
        rclpy.spin_once(n, timeout_sec=0.1)
    out['ready_wall_s'] = round(time.monotonic() - t0, 1)
    # DetachableJoint는 시작할 때 이미 붙어 있을 수 있으므로 먼저 해제한다
    n.suction(False)


def setup_scene(n, out, box_xy, box_yaw=0.0):
    """MoveIt에 흡착컵(부착 충돌 물체)과 물체(세계 충돌 물체)를 알린다."""
    cup = AttachedCollisionObject(link_name=TCP, touch_links=['wrist_3_link', 'tool0', 'flange'])
    cup.object.header.frame_id, cup.object.id = TCP, 'suction_cup'
    cup.object.operation = CollisionObject.ADD
    cup.object.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                                dimensions=[CUP_LEN, 0.02]))
    cp = Pose()
    cp.position.z, cp.orientation.w = CUP_LEN / 2, 1.0
    cup.object.primitive_poses.append(cp)
    box = CollisionObject(id='pick_box', operation=CollisionObject.ADD)
    box.header.frame_id = BASE
    box.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[BOX] * 3))
    bp = Pose()
    bp.position.x, bp.position.y, bp.position.z = box_xy[0], box_xy[1], BOX / 2
    bp.orientation.z, bp.orientation.w = math.sin(box_yaw / 2), math.cos(box_yaw / 2)
    box.primitive_poses.append(bp)
    s = PlanningScene()
    s.robot_state.attached_collision_objects.append(cup)
    s.world.collision_objects.append(box)
    out['scene_ok'] = n.scene(s)


def pick_and_place(n, out, pick_xy, place_xy=PLACE_XY):
    """준비 자세에서 시작해 pick_xy의 물체를 place_xy에 놓고 결과를 out에 채운다."""
    t0 = time.monotonic()
    steps = out.setdefault('steps', [])

    def step(label, fn):
        w = time.monotonic()
        code, extra = fn()
        steps.append({'label': label, 'error_code': code, 'success': code == 1,
                      'extra': extra, 'wall_s': round(time.monotonic() - w, 2)})
        return code == 1

    ok = step('ready', lambda: n.move_joints(READY))
    ref = n.tcp_pose()
    q = ref.orientation
    # tool0 z축의 세계 z 성분: -1이면 정확히 아래
    out['tcp_z_axis_down'] = round(1 - 2 * (q.x * q.x + q.y * q.y), 3)

    top = BOX  # 물체 윗면 높이(지면 위)
    px, py = pick_xy
    ok = ok and step('above pick', lambda: n.move_pose(tcp_at(ref, px, py, top + APPROACH)))
    # 하강: 컵이 물체에 닿기 직전까지. 물체와 컵이 MoveIt에서 겹치지 않도록 GRASP_GAP을 둔다
    ok = ok and step('descend', lambda: n.move_straight(tcp_at(ref, px, py, top + GRASP_GAP)))
    if ok:
        n.suction(True)
        a = AttachedCollisionObject(link_name=TCP, touch_links=['wrist_3_link', 'tool0', 'flange'])
        a.object.id, a.object.operation = 'pick_box', CollisionObject.ADD
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(a)
        out['moveit_attach_ok'] = n.scene(s)
    ok = ok and step('lift', lambda: n.move_straight(tcp_at(ref, px, py, top + APPROACH)))
    out['box_after_lift'] = n.box_state()
    qx, qy = place_xy
    ok = ok and step('above place', lambda: n.move_pose(tcp_at(ref, qx, qy, top + APPROACH)))
    ok = ok and step('lower', lambda: n.move_straight(tcp_at(ref, qx, qy, top + RELEASE_GAP)))
    if ok:
        n.suction(False)
        d = AttachedCollisionObject(link_name=TCP)
        d.object.id, d.object.operation = 'pick_box', CollisionObject.REMOVE
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(d)
        out['moveit_detach_ok'] = n.scene(s)
        n.settle(1.0)
    ok = ok and step('retreat', lambda: n.move_straight(tcp_at(ref, qx, qy, top + APPROACH)))
    ok = ok and step('ready again', lambda: n.move_joints(READY))

    n.settle(1.0)
    final = n.box_state()
    out['box_final'] = final
    err_xy = math.dist(final['xyz'][:2], place_xy)
    out['place_err_xy_m'] = round(err_xy, 4)
    out['place_err_z_m'] = round(final['xyz'][2] - BOX / 2, 4)
    out['success'] = bool(ok and err_xy < 0.01 and final['tilt_deg'] < 5
                          and abs(final['xyz'][2] - BOX / 2) < 0.005)
    out['pick_place_wall_s'] = round(time.monotonic() - t0, 1)
    return out['success']


def main():
    """물체 위치를 Gazebo에서 그대로 읽어(정답 위치) 집는다. 카메라 인식판은 vision_pick_place.py."""
    rclpy.init()
    n = PickPlace()
    out = {}
    t0 = time.monotonic()
    wait_ready(n, out)
    out['box_at_start'] = n.box_state()
    b0 = out['box_at_start']['xyz']
    setup_scene(n, out, b0[:2])
    pick_and_place(n, out, b0[:2])
    out['total_wall_s'] = round(time.monotonic() - t0, 1)
    print(json.dumps(out, indent=2, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
