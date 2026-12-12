"""MoveGroup 액션을 직접 부르는 작은 클라이언트 (UR5e 기준).

MoveIt 2의 Python 바인딩(moveit_py) 없이, move_group 노드가 제공하는 표준 인터페이스만 쓴다.
  /move_action            moveit_msgs/action/MoveGroup      계획(+실행)
  /apply_planning_scene   moveit_msgs/srv/ApplyPlanningScene 충돌 물체 추가·제거
  /compute_ik             moveit_msgs/srv/GetPositionIK      역기구학만 따로 풀기
"""
import math
import time

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
                             OrientationConstraint, PlanningScene, PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

GROUP = 'ur_manipulator'
BASE = 'base_link'
TIP = 'tool0'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
READY = [0.0, -1.571, 1.571, -1.571, -1.571, 0.0]      # 공구(tool0)가 바닥을 향하는 자세
TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'

_ERROR_NAMES = {v: k for k, v in vars(MoveItErrorCodes).items()
                if k.isupper() and isinstance(v, int)}


def error_name(code):
    """MoveItErrorCodes의 숫자를 이름으로 바꾼다. 예: -31 → 'NO_IK_SOLUTION'."""
    return _ERROR_NAMES.get(code, f'UNKNOWN({code})')


def joint_constraints(values, joints=JOINTS, tol=0.001):
    c = Constraints()
    for name, v in zip(joints, values):
        c.joint_constraints.append(JointConstraint(
            joint_name=name, position=float(v), tolerance_above=tol, tolerance_below=tol,
            weight=1.0))
    return c


def pose_constraints(pose, frame=BASE, link=TIP, pos_tol=0.005, rot_tol=0.01):
    """link가 pose(frame 기준)에 오도록 하는 목표: 반지름 pos_tol 구 + 축별 각도 허용 rot_tol."""
    c = Constraints()
    pc = PositionConstraint()
    pc.header.frame_id, pc.link_name, pc.weight = frame, link, 1.0
    pc.constraint_region.primitives.append(
        SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol]))
    pc.constraint_region.primitive_poses.append(pose)
    c.position_constraints.append(pc)
    c.orientation_constraints.append(orientation_constraint(pose, frame, link, rot_tol))
    return c


def orientation_constraint(pose, frame=BASE, link=TIP, tol=0.01):
    oc = OrientationConstraint()
    oc.header.frame_id, oc.link_name, oc.weight = frame, link, 1.0
    oc.orientation = pose.orientation
    oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = tol
    oc.absolute_z_axis_tolerance = tol
    return oc


def shifted(pose, dx=0.0, dy=0.0, dz=0.0):
    """자세는 그대로 두고 위치만 옮긴 새 Pose."""
    q = Pose()
    q.position.x = pose.position.x + dx
    q.position.y = pose.position.y + dy
    q.position.z = pose.position.z + dz
    q.orientation = pose.orientation
    return q


def duration_s(traj):
    """JointTrajectory의 마지막 점 시각(초). 점이 없으면 None."""
    if not traj.points:
        return None
    t = traj.points[-1].time_from_start
    return round(t.sec + t.nanosec / 1e9, 2)


def joint_path_length(traj):
    """관절 공간에서 궤적이 지나간 길이(rad). 같은 목표라도 OMPL은 매번 다른 경로를 낸다."""
    total = 0.0
    for a, b in zip(traj.points, traj.points[1:]):
        total += math.sqrt(sum((y - x) ** 2 for x, y in zip(a.positions, b.positions)))
    return round(total, 3)


class MoveItClient(Node):
    def __init__(self, name='moveit_client'):
        super().__init__(name, parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.move_cli = ActionClient(self, MoveGroup, '/move_action')
        self.scene_cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joints = {}
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)

    def _on_js(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    # ---------- 기다리기 ----------
    def wait(self, fut, timeout=60.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def settle(self, sec=0.5):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self, timeout=120.0):
        """move_group, 장면 서비스, 궤적 제어기, /joint_states가 모두 준비될 때까지 기다린다.

        move_group 액션 서버는 제어기보다 먼저 뜬다. 바로 요청하면 관절값이 모두 0인 상태로
        계획해 START_STATE_IN_COLLISION(-10)이 나거나, 실행 단계에서 CONTROL_FAILED(-4)가 난다.
        """
        t0 = time.monotonic()
        out = {}
        self.move_cli.wait_for_server(timeout_sec=timeout)
        self.scene_cli.wait_for_service(timeout_sec=timeout)
        out['move_group_s'] = round(time.monotonic() - t0, 1)
        ActionClient(self, FollowJointTrajectory, TRAJ_ACTION).wait_for_server(
            timeout_sec=timeout)
        while not all(j in self.joints for j in JOINTS) and time.monotonic() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.settle(1.0)
        out['controller_s'] = round(time.monotonic() - t0, 1)
        return out

    # ---------- 상태 ----------
    def ee_pose(self, frame=BASE, link=TIP):
        t = self.tf_buffer.lookup_transform(frame, link, rclpy.time.Time()).transform
        p = Pose()
        p.position.x, p.position.y, p.position.z = (
            t.translation.x, t.translation.y, t.translation.z)
        p.orientation = t.rotation
        return p

    def joint_error(self, values):
        return max(abs(self.joints.get(n, math.nan) - v) for n, v in zip(JOINTS, values))

    # ---------- 계획·실행 ----------
    def request(self, goal_constraints, plan_only=False, path_constraints=None,
                planning_time=5.0, attempts=5, replan=True, pipeline_id='', planner_id='',
                velocity=0.5):
        """액션 MoveGroup을 한 번 보낸다. 결과는 dict(재시도는 부르는 쪽에서 한다)."""
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name = GROUP
        # 출발 상태 = 현재 상태. 비워 두면 동작은 같지만 move_group이 단계마다
        # 'Found empty JointState message' 오류 로그를 남긴다
        r.start_state.is_diff = True
        r.pipeline_id = pipeline_id      # 비우면 기본 파이프라인(ompl)
        r.planner_id = planner_id        # 비우면 파이프라인의 기본 플래너
        r.num_planning_attempts = attempts
        r.allowed_planning_time = planning_time
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = velocity
        r.goal_constraints = [goal_constraints]
        if path_constraints is not None:
            r.path_constraints = path_constraints
        goal.planning_options.plan_only = plan_only
        # 후처리 뒤 충돌로 INVALID_MOTION_PLAN(-2)이 나면 move_group이 스스로 다시 계획한다
        goal.planning_options.replan = replan
        goal.planning_options.replan_attempts = 3
        w0 = time.monotonic()
        handle = self.wait(self.move_cli.send_goal_async(goal))
        res = self.wait(handle.get_result_async(), timeout=120).result
        traj = res.planned_trajectory.joint_trajectory
        wall = time.monotonic() - w0
        if not plan_only:
            self.settle(0.3)                 # 실행 뒤 /joint_states·TF가 따라오도록
        return {
            'error_code': res.error_code.val,
            'error': error_name(res.error_code.val),
            'success': res.error_code.val == MoveItErrorCodes.SUCCESS,
            'traj_points': len(traj.points),
            'traj_duration_s': duration_s(traj),
            'joint_path_rad': joint_path_length(traj),
            'planning_time_field': round(res.planning_time, 3),
            'wall_s': round(wall, 3),
        }

    def joint_goal(self, values, **kw):
        return self.request(joint_constraints(values), **kw)

    def pose_goal(self, pose, **kw):
        return self.request(pose_constraints(pose), **kw)

    def compute_ik(self, pose, avoid_collisions=True, timeout=0.1):
        """IK(역기구학)만 풀어 본다. 반환: (에러 이름, 관절값 목록 또는 None)."""
        req = GetPositionIK.Request()
        ik = req.ik_request
        ik.group_name, ik.ik_link_name = GROUP, TIP
        ik.robot_state.is_diff = True    # 시드·충돌 검사 기준 = 현재 상태
        ik.pose_stamped.header.frame_id = BASE
        ik.pose_stamped.pose = pose
        ik.avoid_collisions = avoid_collisions
        ik.timeout.nanosec = int(timeout * 1e9)
        res = self.wait(self.ik_cli.call_async(req))
        sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        values = [round(sol[j], 3) for j in JOINTS] if res.error_code.val == 1 else None
        return error_name(res.error_code.val), values

    # ---------- 계획 장면 ----------
    def add_box(self, obj_id, size, xyz, frame=BASE):
        obj = CollisionObject()
        obj.header.frame_id, obj.id, obj.operation = frame, obj_id, CollisionObject.ADD
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
        p = Pose()
        p.position.x, p.position.y, p.position.z = xyz
        p.orientation.w = 1.0
        obj.primitive_poses.append(p)
        return self._apply(obj)

    def remove(self, obj_id, frame=BASE):
        obj = CollisionObject()
        obj.header.frame_id, obj.id, obj.operation = frame, obj_id, CollisionObject.REMOVE
        return self._apply(obj)

    def _apply(self, obj):
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects.append(obj)
        req = ApplyPlanningScene.Request(scene=scene)
        return self.wait(self.scene_cli.call_async(req)).success
