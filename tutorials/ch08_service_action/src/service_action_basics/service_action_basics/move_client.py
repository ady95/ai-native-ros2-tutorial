"""MoveDistance 액션 클라이언트. 사용법: move_client <거리> <속도> [취소까지 초]."""
import sys
import time

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from tutorial_interfaces.action import MoveDistance


def main():
    distance, speed = float(sys.argv[1]), float(sys.argv[2])
    cancel_after = float(sys.argv[3]) if len(sys.argv) > 3 else None
    rclpy.init()
    node = Node('move_client')
    client = ActionClient(node, MoveDistance, 'move_distance')
    if not client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error('move_distance 액션 서버가 없습니다')
        sys.exit(1)

    def on_feedback(msg):
        fb = msg.feedback
        print(f'피드백: {fb.traveled_m:.2f} m ({fb.progress * 100:.0f}%)')

    goal = MoveDistance.Goal(distance_m=distance, speed_mps=speed)
    send_future = client.send_goal_async(goal, feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(node, send_future)
    handle = send_future.result()
    if not handle.accepted:
        print('목표가 거부되었습니다')
        sys.exit(2)
    result_future = handle.get_result_async()
    start = time.monotonic()
    while not result_future.done():
        rclpy.spin_once(node, timeout_sec=0.05)
        if cancel_after is not None and time.monotonic() - start > cancel_after:
            print('취소 요청')
            rclpy.spin_until_future_complete(node, handle.cancel_goal_async())
            cancel_after = None
    res = result_future.result()
    status = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
              GoalStatus.STATUS_CANCELED: 'CANCELED',
              GoalStatus.STATUS_ABORTED: 'ABORTED'}.get(res.status, str(res.status))
    print(f'결과: {status} traveled={res.result.traveled_m:.2f} m message={res.result.message}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
