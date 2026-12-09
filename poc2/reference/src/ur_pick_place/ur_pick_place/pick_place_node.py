"""UR5e + 흡착 그리퍼로 상자를 한 번 옮긴다(MoveIt 2 move_group 사용).

순서: 준비 자세 → 상자 위 → 직선 하강 → 흡착 → 직선 상승 → 놓을 자리 위 → 직선 하강 → 해제 → 상승 → 준비 자세
상태: /pick_place/status  READY → PICKED → PLACED → DONE, 실패하면 FAILED <이유>
"""
import time

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, OrientationConstraint, PlanningScene,
                             PositionConstraint)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformListener

from ur_pick_place.geometry import BOX, CUP_LEN, parse_xy, tool0_z_for_tip

GROUP, BASE, TCP = 'ur_manipulator', 'base_link', 'tool0'
JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
READY = [0.0, -1.571, 1.571, -1.571, -1.571, 0.0]   # 공구가 아래를 향하는 자세
APPROACH = 0.10         # 상자 위 접근 높이(컵 끝 기준)
GRASP_GAP = 0.002       # 흡착 직전 컵 끝과 상자 윗면 사이
RELEASE_GAP = 0.005     # 내려놓을 때 상자 바닥과 지면 사이
PLAN_RETRIES = 3
TOUCH = ['wrist_3_link', 'tool0', 'flange']


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place_node')
        self.declare_parameter('box_xy', [0.45, -0.25])
        self.declare_parameter('place_xy', [0.45, 0.25])
        self.box_xy = parse_xy(self.get_parameter('box_xy').value, 'box_xy')
        self.place_xy = parse_xy(self.get_parameter('place_xy').value, 'place_xy')
        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/pick_place/status', qos)
        self.move_cli = ActionClient(self, MoveGroup, '/move_action')
        self.exec_cli = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.cart_cli = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.scene_cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.attach_pub = self.create_publisher(Empty, '/gripper/attach', 10)
        self.detach_pub = self.create_publisher(Empty, '/gripper/detach', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.joints = {}
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)

    # ---------- 공통 ----------
    def publish_status(self, text):
        self.get_logger().info(f'status: {text}')
        self.status_pub.publish(String(data=text))

    def wait(self, fut, timeout=60.0):
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done():
            raise TimeoutError('timed out waiting for MoveIt')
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

    def scene(self, s):
        s.is_diff = True
        s.robot_state.is_diff = True
        return self.wait(self.scene_cli.call_async(ApplyPlanningScene.Request(scene=s))).success

    # ---------- 준비 ----------
    def wait_ready(self):
        """MoveIt·제어기·관절 상태·TF가 모두 준비될 때까지 기다린다."""
        for cli in (self.move_cli, self.exec_cli):
            if not cli.wait_for_server(timeout_sec=120):
                raise RuntimeError('MoveIt action server not available')
        for srv in (self.cart_cli, self.scene_cli):
            if not srv.wait_for_service(timeout_sec=60):
                raise RuntimeError('MoveIt service not available')
        ctrl = ActionClient(self, FollowJointTrajectory,
                            '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        if not ctrl.wait_for_server(timeout_sec=120):
            raise RuntimeError('trajectory controller not available')
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(j in self.joints for j in JOINTS) and \
                    self.tf_buffer.can_transform(BASE, TCP, rclpy.time.Time()):
                break
        else:
            raise RuntimeError('joint states / TF not available')
        # DetachableJoint는 시작할 때 이미 붙어 있으므로 먼저 해제한다
        self.suction(False)

    def setup_scene(self):
        """MoveIt에 흡착컵(부착 충돌 물체)과 상자(세계 충돌 물체)를 알린다."""
        cup = AttachedCollisionObject(link_name=TCP, touch_links=TOUCH)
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
        bp.position.x, bp.position.y, bp.position.z = self.box_xy[0], self.box_xy[1], BOX / 2
        bp.orientation.w = 1.0
        box.primitive_poses.append(bp)
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(cup)
        s.world.collision_objects.append(box)
        if not self.scene(s):
            raise RuntimeError('planning scene update failed')

    # ---------- 동작 ----------
    def _send_move(self, constraints):
        goal = MoveGroup.Goal()
        r = goal.request
        r.group_name, r.num_planning_attempts, r.allowed_planning_time = GROUP, 5, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = 0.5
        r.goal_constraints = [constraints]
        goal.planning_options.plan_only = False
        goal.planning_options.replan, goal.planning_options.replan_attempts = True, 3
        for _ in range(PLAN_RETRIES):
            handle = self.wait(self.move_cli.send_goal_async(goal))
            res = self.wait(handle.get_result_async(), timeout=120).result
            if res.error_code.val == 1:
                return True
        return False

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

    def move_straight(self, pose):
        """현재 위치에서 pose까지 직선(Cartesian) 이동."""
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE
        req.start_state.is_diff = True
        req.group_name, req.link_name = GROUP, TCP
        req.waypoints = [pose]
        req.max_step = 0.005
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = 0.2
        req.max_acceleration_scaling_factor = 0.2
        res = self.wait(self.cart_cli.call_async(req))
        if res.fraction < 0.99:
            return False
        handle = self.wait(self.exec_cli.send_goal_async(ExecuteTrajectory.Goal(
            trajectory=res.solution)))
        return self.wait(handle.get_result_async(), timeout=120).result.error_code.val == 1

    def suction(self, on):
        (self.attach_pub if on else self.detach_pub).publish(Empty())
        self.settle(0.5)

    def attach_in_scene(self, attach):
        a = AttachedCollisionObject(link_name=TCP, touch_links=TOUCH)
        a.object.id = 'pick_box'
        a.object.operation = CollisionObject.ADD if attach else CollisionObject.REMOVE
        s = PlanningScene()
        s.robot_state.attached_collision_objects.append(a)
        return self.scene(s)

    def run(self):
        def tcp_at(x, y, tip_z):
            p = Pose()
            p.position.x, p.position.y, p.position.z = x, y, tool0_z_for_tip(tip_z)
            p.orientation = ref.orientation
            return p

        def need(ok, what):
            if not ok:
                raise RuntimeError(what)

        self.wait_ready()
        self.setup_scene()
        self.publish_status('READY')
        need(self.move_joints(READY), 'ready pose')
        ref = self.tcp_pose()
        (px, py), (qx, qy), top = self.box_xy, self.place_xy, BOX
        need(self.move_pose(tcp_at(px, py, top + APPROACH)), 'above pick')
        need(self.move_straight(tcp_at(px, py, top + GRASP_GAP)), 'descend')
        self.suction(True)
        need(self.attach_in_scene(True), 'attach in planning scene')
        need(self.move_straight(tcp_at(px, py, top + APPROACH)), 'lift')
        self.publish_status('PICKED')
        need(self.move_pose(tcp_at(qx, qy, top + APPROACH)), 'above place')
        need(self.move_straight(tcp_at(qx, qy, top + RELEASE_GAP)), 'lower')
        self.suction(False)
        need(self.attach_in_scene(False), 'detach in planning scene')
        self.settle(1.0)
        self.publish_status('PLACED')
        need(self.move_straight(tcp_at(qx, qy, top + APPROACH)), 'retreat')
        need(self.move_joints(READY), 'ready pose again')
        self.publish_status('DONE')


def main():
    rclpy.init()
    node = PickPlace()
    try:
        try:
            node.run()
        except (RuntimeError, TimeoutError) as e:
            node.publish_status(f'FAILED {e}')
        # 상태 토픽(transient_local)을 늦게 붙는 구독자도 받도록 Ctrl+C까지 남는다
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
