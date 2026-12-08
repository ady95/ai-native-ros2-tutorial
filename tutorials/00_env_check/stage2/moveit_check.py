#!/usr/bin/env python3
"""MoveIt 2 기준 시나리오: 관절 목표, 자세 목표, 장애물 회피를 계획·실행한다.

Panda(mock 하드웨어):  ros2 launch ./panda_headless.launch.py  →  python3 moveit_check.py
UR(Gazebo):            ros2 launch ../../01_common_robots/ur/ur_headless.launch.py
                       →  python3 moveit_check.py --robot ur
"""
import argparse
import json
import math
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

ROBOTS = {
    'panda': {
        'group': 'panda_arm', 'base': 'panda_link0', 'tip': 'panda_link8',
        'joints': [f'panda_joint{i}' for i in range(1, 8)],
        'ready': [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
        'other': [0.6, -0.4, -0.3, -2.0, 0.2, 1.8, 0.5],
        'traj_action': '/panda_arm_controller/follow_joint_trajectory',
        'planning_time_s': 5.0, 'pose_dy': 0.25,
    },
    'ur': {
        'group': 'ur_manipulator', 'base': 'base_link', 'tip': 'tool0',
        'joints': ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                   'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'],
        'ready': [0.0, -1.571, 1.571, -1.571, -1.571, 0.0],
        'other': [0.8, -1.2, 1.3, -1.7, -1.571, 0.5],
        'traj_action': '/scaled_joint_trajectory_controller/follow_joint_trajectory',
        'planning_time_s': 5.0,
        # UR은 손목이 옆으로 약 0.13 m 튀어나와 있어, 목표 B가 벽에서 0.25 m면 IK 해에 따라
        # 손목·팔뚝이 벽과 겹친다(10회 중 3회 재시도 3번 모두 실패) → 0.30 m로 띄운다.
        'pose_dy': 0.30,
    },
}
_args = argparse.ArgumentParser()
_args.add_argument('--robot', choices=ROBOTS, default='panda')
CFG = ROBOTS[_args.parse_args().robot]
GROUP, BASE, TIP, JOINTS = CFG['group'], CFG['base'], CFG['tip'], CFG['joints']
READY, OTHER = CFG['ready'], CFG['other']
PLAN_RETRIES = 3


class MoveItCheck(Node):
    def __init__(self):
        super().__init__('moveit_check')
        self.client = ActionClient(self, MoveGroup, '/move_action')
        self.scene_cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joints = {}
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg):
        self.joints.update(dict(zip(msg.name, msg.position)))

    def wait(self, fut, timeout=60.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def settle(self, sec=0.5):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def ee_pose(self):
        t = self.tf_buffer.lookup_transform(BASE, TIP, rclpy.time.Time()).transform
        p = Pose()
        p.position.x, p.position.y, p.position.z = t.translation.x, t.translation.y, t.translation.z
        p.orientation = t.rotation
        return p

    def move(self, constraints, label):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = CFG['planning_time_s']
        req.max_velocity_scaling_factor = 0.5
        req.max_acceleration_scaling_factor = 0.5
        req.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        # 후처리(스무딩·시간 매개변수화) 후 충돌로 INVALID_MOTION_PLAN(-2)이 나면 다시 계획
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        w0 = time.monotonic()
        # 계획 자체가 실패(FAILURE 99999, PLANNING_FAILED -1)하면 클라이언트에서 다시 요청한다.
        # OMPL은 무작위 표본 기반이라 같은 문제도 회차마다 결과가 다르다. 시도 횟수는 결과에 남긴다.
        for attempt in range(1, PLAN_RETRIES + 1):
            handle = self.wait(self.client.send_goal_async(goal))
            res = self.wait(handle.get_result_async(), timeout=120).result
            if res.error_code.val not in (99999, -1):
                break
        traj = res.planned_trajectory.joint_trajectory
        dur = traj.points[-1].time_from_start if traj.points else None
        self.settle()
        return {
            'label': label,
            'error_code': res.error_code.val,
            'success': res.error_code.val == 1,
            'attempts': attempt,
            'traj_points': len(traj.points),
            'traj_duration_s': round(dur.sec + dur.nanosec / 1e9, 2) if dur else None,
            'wall_s': round(time.monotonic() - w0, 2),
        }

    def joint_goal(self, values, label):
        c = Constraints()
        for name, v in zip(JOINTS, values):
            c.joint_constraints.append(JointConstraint(
                joint_name=name, position=v, tolerance_above=0.001, tolerance_below=0.001,
                weight=1.0))
        r = self.move(c, label)
        r['max_joint_err_rad'] = round(max(abs(self.joints.get(n, math.nan) - v)
                                           for n, v in zip(JOINTS, values)), 4)
        return r

    def pose_goal(self, pose, label):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id, pc.link_name, pc.weight = BASE, TIP, 1.0
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(pose)
        oc = OrientationConstraint()
        oc.header.frame_id, oc.link_name, oc.weight = BASE, TIP, 1.0
        oc.orientation = pose.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = 0.01
        oc.absolute_z_axis_tolerance = 0.01
        c.position_constraints.append(pc)
        c.orientation_constraints.append(oc)
        r = self.move(c, label)
        cur = self.ee_pose().position
        r['pos_err_m'] = round(math.dist((cur.x, cur.y, cur.z),
                                         (pose.position.x, pose.position.y, pose.position.z)), 4)
        return r

    def set_box(self, add, center=None):
        obj = CollisionObject()
        obj.header.frame_id, obj.id = BASE, 'wall'
        if add:
            obj.operation = CollisionObject.ADD
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                                 dimensions=[0.25, 0.02, 0.25]))
            p = Pose()
            p.position.x, p.position.y, p.position.z = center
            p.orientation.w = 1.0
            obj.primitive_poses.append(p)
        else:
            obj.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects.append(obj)
        return self.wait(self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))).success


def shifted(p, dy=0.0, dz=0.0):
    q = Pose()
    q.position.x, q.position.y, q.position.z = p.position.x, p.position.y + dy, p.position.z + dz
    q.orientation = p.orientation
    return q


def main():
    rclpy.init()
    node = MoveItCheck()
    out = {'steps': []}
    t0 = time.monotonic()
    node.client.wait_for_server(timeout_sec=120)
    node.scene_cli.wait_for_service(timeout_sec=60)
    out['move_group_ready_wall_s'] = round(time.monotonic() - t0, 1)
    # move_group이 먼저 떠도 제어기와 /joint_states가 준비되기 전에 요청하면
    # START_STATE_IN_COLLISION(-10, 관절값이 모두 0) 또는 CONTROL_FAILED(-4)가 난다.
    traj_cli = ActionClient(node, FollowJointTrajectory, CFG['traj_action'])
    traj_cli.wait_for_server(timeout_sec=120)
    while not all(j in node.joints for j in JOINTS) and time.monotonic() - t0 < 120:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.settle(1.0)
    out['controllers_ready_wall_s'] = round(time.monotonic() - t0, 1)
    s = out['steps']

    s.append(node.joint_goal(READY, 'joint: ready'))
    s.append(node.joint_goal(OTHER, 'joint: other'))
    s.append(node.joint_goal(READY, 'joint: ready again'))
    ready = node.ee_pose()
    out['ready_ee'] = [round(v, 3) for v in (ready.position.x, ready.position.y, ready.position.z)]

    dy = CFG['pose_dy']
    a, b = shifted(ready, dy=-dy, dz=-0.15), shifted(ready, dy=+dy, dz=-0.15)
    s.append(node.pose_goal(a, f'pose: A (y-{dy}, z-0.15)'))
    s.append(node.pose_goal(b, 'pose: A->B free'))
    s.append(node.pose_goal(a, 'pose: B->A free'))

    # A와 B 사이(준비 자세의 y)에 얇은 벽을 세우고 다시 A→B
    out['box_added'] = node.set_box(True, (a.position.x, ready.position.y, a.position.z))
    s.append(node.pose_goal(b, 'pose: A->B with wall'))
    out['box_removed'] = node.set_box(False)

    out['success'] = sum(x['success'] for x in s)
    out['total'] = len(s)
    print(json.dumps(out, indent=2, ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
