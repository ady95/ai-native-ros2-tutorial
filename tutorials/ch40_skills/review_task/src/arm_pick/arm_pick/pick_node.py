"""UR5e 시뮬레이션(ur_sim_control + move_group)에서 상자 하나를 집어 옮기는 노드.

순서: 준비 자세 → 상자 위 → 하강 → 흡착 → 상승 → 목표 위 → 하강 → 해제 → 상승.
진행 상태는 /pick_status(std_msgs/String)로 READY, PICKED, PLACED, DONE 또는 FAILED <이유>.
"""
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, MotionPlanRequest, PositionConstraint
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
READY = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
BOX = (0.45, -0.25)
GOAL = (0.45, 0.25)


class PickNode(Node):

    def __init__(self):
        super().__init__('pick_node')
        self.move = ActionClient(self, MoveGroup, '/move_action')
        self.traj = ActionClient(
            self, FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory')
        self.status = self.create_publisher(String, '/pick_status', 10)
        self.attach = self.create_publisher(Empty, '/box/attach', 10)
        self.detach = self.create_publisher(Empty, '/box/detach', 10)

    def say(self, text):
        self.status.publish(String(data=text))
        self.get_logger().info(text)

    def go_joints(self, positions, seconds=3.0):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        point = JointTrajectoryPoint(positions=positions)
        point.time_from_start = Duration(sec=int(seconds))
        goal.trajectory.points = [point]
        return self._run(self.traj, goal)

    def go_pose(self, x, y, z):
        target = PoseStamped()
        target.header.frame_id = 'base_link'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = x, y, z
        target.pose.orientation.x = 1.0                  # 공구가 아래를 보게
        region = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])
        pc = PositionConstraint(link_name='tool0', header=target.header)
        pc.constraint_region.primitives = [region]
        pc.constraint_region.primitive_poses = [target.pose]
        pc.weight = 1.0
        req = MotionPlanRequest(group_name='ur_manipulator', num_planning_attempts=5,
                                allowed_planning_time=5.0,
                                max_velocity_scaling_factor=0.3,
                                max_acceleration_scaling_factor=0.3)
        req.goal_constraints = [Constraints(position_constraints=[pc])]
        goal = MoveGroup.Goal(request=req)
        goal.planning_options.plan_only = False
        return self._run(self.move, goal)

    def _run(self, client, goal):
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            return False
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        return True

    def run(self):
        self.move.wait_for_server()
        self.say('READY')
        steps = [
            lambda: self.go_joints(READY),
            lambda: self.go_pose(BOX[0], BOX[1], 0.30),
            lambda: self.go_pose(BOX[0], BOX[1], 0.15),
            lambda: self.attach.publish(Empty()) or True,
            lambda: self.go_pose(BOX[0], BOX[1], 0.30),
            lambda: self.say('PICKED') or True,
            lambda: self.go_pose(GOAL[0], GOAL[1], 0.30),
            lambda: self.go_pose(GOAL[0], GOAL[1], 0.15),
            lambda: self.detach.publish(Empty()) or True,
            lambda: self.go_pose(GOAL[0], GOAL[1], 0.30),
        ]
        for i, step in enumerate(steps):
            if not step():
                self.say(f'FAILED step {i}')
                return
        self.say('PLACED')
        self.say('DONE')


def main():
    rclpy.init()
    node = PickNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()
