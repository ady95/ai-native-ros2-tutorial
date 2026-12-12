"""지정한 거리를 '이동'하며 진행 상황을 알리는 액션 서버 (실제 로봇 없이 시간으로 흉내 낸다)."""
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from tutorial_interfaces.action import MoveDistance

MAX_SPEED = 1.0   # m/s
STEP_S = 0.1      # 피드백 주기


class MoveServer(Node):

    def __init__(self):
        super().__init__('move_server')
        self.server = ActionServer(
            self, MoveDistance, 'move_distance',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=ReentrantCallbackGroup())

    def on_goal(self, goal):
        if goal.distance_m <= 0.0 or not 0.0 < goal.speed_mps <= MAX_SPEED:
            self.get_logger().warn(f'목표 거부: {goal.distance_m} m, {goal.speed_mps} m/s')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_cancel(self, goal_handle):
        self.get_logger().info('취소 요청 수락')
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        goal = goal_handle.request
        traveled = 0.0
        feedback = MoveDistance.Feedback()
        # distance_m은 float32라 0.1을 세 번 더한 값과 정확히 같지 않다 → 작은 여유를 둔다
        while traveled < goal.distance_m - 1e-6:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return MoveDistance.Result(success=False, traveled_m=traveled,
                                           message='canceled')
            time.sleep(STEP_S)
            traveled = min(goal.distance_m, traveled + goal.speed_mps * STEP_S)
            feedback.traveled_m = traveled
            feedback.progress = traveled / goal.distance_m
            goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return MoveDistance.Result(success=True, traveled_m=traveled, message='arrived')


def main():
    rclpy.init()
    node = MoveServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
