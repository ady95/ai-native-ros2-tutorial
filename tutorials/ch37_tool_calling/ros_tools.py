"""
37장: LLM 도구 이름을 실제 ROS 2 인터페이스 호출로 바꾸는 노드.

  get_robot_state  → /joint_states 구독값
  list_controllers → /controller_manager/list_controllers 서비스
  move_joint, move_joint_by, move_to_pose → /joint_trajectory_controller/follow_joint_trajectory 액션
  stop_motion      → 진행 중인 액션 goal 취소
"""
import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tool_schema import JOINTS, POSES, validate
from trajectory_msgs.msg import JointTrajectoryPoint

ACTION = '/joint_trajectory_controller/follow_joint_trajectory'


class ArmTools(Node):
    """도구 이름 → ROS 2 호출. 별도 스레드에서 spin하므로 call()은 그냥 부르면 된다."""

    def __init__(self, executor_cls=MultiThreadedExecutor):
        super().__init__('llm_arm_tools')
        self.joints = {}
        self.moving_goal = None
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.ctrl = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.act = ActionClient(self, FollowJointTrajectory, ACTION)
        # 39-3: MultiThreadedExecutor는 250 Hz /joint_states에서 CPU를 100% 넘게 써서 같은
        # 프로세스의 다른 스레드를 수 초씩 굶길 수 있다. 39장은 SingleThreadedExecutor를 넘긴다
        self.executor_ = executor_cls()
        self.executor_.add_node(self)
        self.spin_thread = threading.Thread(target=self.executor_.spin, daemon=True)
        self.spin_thread.start()
        t0 = time.time()
        while len(self.joints) < 6 and time.time() - t0 < 10:
            time.sleep(0.1)

    def close(self):
        self.executor_.shutdown()
        self.spin_thread.join(timeout=2.0)   # spin 스레드가 끝나기 전에 종료하면 abort가 난다
        rclpy.shutdown()

    def _on_js(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    # ---- LLM이 부르는 입구: 검사 → 실행 → 결과 dict ----
    def call(self, name, args):
        current = dict(self.joints) if len(self.joints) >= 6 else None
        ok, checked = validate(name, args, current)
        if not ok:
            return {'ok': False, 'error': checked}
        return getattr(self, name)(**checked)

    def get_robot_state(self):
        return {'ok': True, 'moving': self.moving_goal is not None,
                'joints_rad': {j: round(self.joints[j], 3) for j in JOINTS}}

    def list_controllers(self):
        if not self.ctrl.wait_for_service(timeout_sec=3.0):
            return {'ok': False, 'error': 'controller_manager not available'}
        res = self._wait(self.ctrl.call_async(ListControllers.Request()), 5.0)
        if res is None:
            return {'ok': False, 'error': 'list_controllers timed out'}
        return {'ok': True, 'controllers': {c.name: c.state for c in res.controller}}

    def move_joint(self, joint, position_rad, duration_s):
        target = [self.joints[j] for j in JOINTS]
        target[JOINTS.index(joint)] = position_rad
        return self._send(target, duration_s)

    def move_joint_by(self, joint, delta_rad, position_rad, duration_s):
        return self.move_joint(joint, position_rad, duration_s)   # validate()가 절대값을 채워 준다

    def move_to_pose(self, name, duration_s):
        return self._send(POSES[name], duration_s)

    def stop_motion(self):
        if self.moving_goal is None:
            return {'ok': True, 'result': 'nothing to stop'}
        self._wait(self.moving_goal.cancel_goal_async(), 3.0)
        return {'ok': True, 'result': 'cancel requested'}

    # ---- 실행 결과는 '보냈다'가 아니라 '도착했다'로 확인해서 돌려준다 ----
    def _send(self, target, duration_s):
        if not self.act.wait_for_server(timeout_sec=3.0):
            return {'ok': False, 'error': 'trajectory controller not available'}
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        sec = int(duration_s)
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(q) for q in target],
            time_from_start=Duration(sec=sec, nanosec=int((duration_s - sec) * 1e9)))]
        handle = self._wait(self.act.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            return {'ok': False, 'error': 'goal rejected by controller'}
        self.moving_goal = handle
        res = self._wait(handle.get_result_async(), duration_s + 5.0)
        self.moving_goal = None
        if res is None:
            return {'ok': False, 'error': 'no result (timeout)'}
        time.sleep(0.3)                     # 마지막 /joint_states를 받을 시간
        err = max(abs(self.joints[j] - q) for j, q in zip(JOINTS, target))
        return {'ok': res.result.error_code == 0 and err < 0.05,
                'error_code': res.result.error_code, 'max_error_rad': round(err, 3),
                'joints_rad': {j: round(self.joints[j], 3) for j in JOINTS}}

    @staticmethod
    def _wait(future, timeout):
        t0 = time.time()
        while not future.done() and time.time() - t0 < timeout:
            time.sleep(0.02)
        return future.result() if future.done() else None


def make_tools(executor_cls=MultiThreadedExecutor):
    rclpy.init()
    return ArmTools(executor_cls)
