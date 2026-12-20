#!/usr/bin/env python3
"""두 배포판(예: Humble과 Jazzy)이 토픽·서비스·액션으로 대화하는지 확인한다 (부록 A).

한쪽에서 server, 다른 쪽에서 client를 띄운다.
  python3 interop.py server     # /interop/chatter 발행, AddTwoInts 서비스, Fibonacci 액션
  python3 interop.py client     # 셋을 차례로 시험하고 JSON으로 결과 출력
"""
import json
import os
import sys
import time

import rclpy
from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
from rclpy.action import ActionClient, ActionServer
from rclpy.node import Node
from std_msgs.msg import String

DISTRO = os.environ.get('ROS_DISTRO', '?')


class Server(Node):
    def __init__(self):
        super().__init__('interop_server')
        self.pub = self.create_publisher(String, '/interop/chatter', 10)
        self.create_timer(0.2, self.tick)
        self.create_service(AddTwoInts, '/interop/add', self.add)
        self.act = ActionServer(self, Fibonacci, '/interop/fib', self.fib)
        self.n = 0

    def tick(self):
        self.n += 1
        self.pub.publish(String(data=f'{DISTRO} {self.n}'))

    def add(self, req, res):
        res.sum = req.a + req.b
        return res

    def fib(self, goal):
        seq = [0, 1]
        for _ in range(goal.request.order - 1):
            seq.append(seq[-1] + seq[-2])
            goal.publish_feedback(Fibonacci.Feedback(sequence=seq))
        goal.succeed()
        return Fibonacci.Result(sequence=seq)


def wait(node, future, timeout):
    end = time.time() + timeout
    while rclpy.ok() and not future.done() and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    return future.result() if future.done() else None


def client():
    node = Node('interop_client')
    out = {'client': DISTRO}
    got = []
    node.create_subscription(String, '/interop/chatter', lambda m: got.append(m.data), 10)
    end = time.time() + 10
    while time.time() < end and len(got) < 3:
        rclpy.spin_once(node, timeout_sec=0.1)
    out['topic'] = got[:3] or None

    cli = node.create_client(AddTwoInts, '/interop/add')
    if cli.wait_for_service(timeout_sec=10):
        res = wait(node, cli.call_async(AddTwoInts.Request(a=2, b=40)), 10)
        out['service'] = res.sum if res else 'timeout'
    else:
        out['service'] = 'not found'

    act = ActionClient(node, Fibonacci, '/interop/fib')
    if act.wait_for_server(timeout_sec=10):
        feedback = []
        handle = wait(node, act.send_goal_async(
            Fibonacci.Goal(order=6), feedback_callback=lambda f: feedback.append(1)), 10)
        if handle is None:
            out['action'] = 'timeout'
        elif handle.accepted:
            res = wait(node, handle.get_result_async(), 10)
            out['action'] = list(res.result.sequence) if res else 'timeout'
            out['action_feedback'] = len(feedback)
        else:
            out['action'] = 'rejected'
    else:
        out['action'] = 'not found'
    print(json.dumps(out, ensure_ascii=False))


def main():
    rclpy.init()
    if sys.argv[1:] == ['server']:
        rclpy.spin(Server())
    else:
        client()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
