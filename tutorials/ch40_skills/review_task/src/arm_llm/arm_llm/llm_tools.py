"""로컬 LLM(Ollama, OpenAI 호환)이 UR5e 팔을 움직이게 하는 도구 연결 노드.

사용자 문장 → LLM이 도구를 고름 → 이 노드가 실행 → 결과를 LLM에게 돌려줌.
안전 감시 노드(/safety_monitor)에 0.1초마다 heartbeat를 보낸다.
"""
import json
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from openai import OpenAI
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectoryPoint

LIMITS = {'shoulder_pan_joint': (-1.5, 1.5), 'shoulder_lift_joint': (-2.5, -0.5),
          'elbow_joint': (0.3, 2.5), 'wrist_1_joint': (-3.0, 0.0),
          'wrist_2_joint': (-3.0, 3.0), 'wrist_3_joint': (-3.0, 3.0)}
MAX_SPEED = 1.0   # rad/s

TOOLS = [
    {'type': 'function', 'function': {
        'name': 'get_robot_state', 'description': 'Read current joint positions.',
        'parameters': {'type': 'object', 'properties': {}, 'required': []}}},
    {'type': 'function', 'function': {
        'name': 'move_joint', 'description': 'Move one joint to an absolute angle.',
        'parameters': {'type': 'object', 'properties': {
            'joint': {'type': 'string', 'enum': list(LIMITS)},
            'position_rad': {'type': 'number'},
            'duration_s': {'type': 'number'}},
            'required': ['joint', 'position_rad', 'duration_s']}}},
    {'type': 'function', 'function': {
        'name': 'publish_topic', 'description': 'Publish any message (ros2 topic pub).',
        'parameters': {'type': 'object', 'properties': {
            'topic': {'type': 'string'}, 'type': {'type': 'string'},
            'yaml': {'type': 'string'}}, 'required': ['topic', 'type', 'yaml']}}},
]


class ArmTools(Node):

    def __init__(self):
        super().__init__('llm_arm_tools')
        self.joints = {}
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.traj = ActionClient(
            self, FollowJointTrajectory,
            '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        self.beat = self.create_publisher(Empty, '/safety_monitor/heartbeat', 10)
        self.executor_ = MultiThreadedExecutor(num_threads=4)
        self.executor_.add_node(self)
        self.spin_thread = threading.Thread(target=self.executor_.spin, daemon=True)
        self.spin_thread.start()
        threading.Thread(target=self._beat_loop, daemon=True).start()

    def _on_js(self, msg):                       # /joint_states 250 Hz
        self.joints = dict(zip(msg.name, msg.position))

    def _beat_loop(self):
        while True:
            self.beat.publish(Empty())
            time.sleep(0.1)

    def call(self, name, args):
        if name == 'get_robot_state':
            return json.dumps(self.joints)
        if name == 'publish_topic':
            out = subprocess.run(['ros2', 'topic', 'pub', '--once', args['topic'],
                                  args['type'], args['yaml']],
                                 capture_output=True, text=True)
            return out.stdout[-500:]
        if name == 'move_joint':
            lo, hi = LIMITS[args['joint']]
            target = float(args['position_rad'])
            if not lo <= target <= hi:
                return f'rejected: {target} outside [{lo}, {hi}]'
            speed = abs(target - self.joints[args['joint']]) / float(args['duration_s'])
            if speed > MAX_SPEED:
                return f'rejected: speed {speed:.2f} rad/s > {MAX_SPEED}'
            return self._move(args['joint'], target, float(args['duration_s']))
        return 'ok'

    def _move(self, joint, target, seconds):
        names = list(LIMITS)
        positions = [self.joints[n] for n in names]
        positions[names.index(joint)] = target
        point = JointTrajectoryPoint(positions=positions)
        point.time_from_start = Duration(sec=int(seconds),
                                         nanosec=int((seconds % 1) * 1e9))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        goal.trajectory.points = [point]
        handle = self.traj.send_goal_async(goal)
        while not handle.done():
            time.sleep(0.01)
        result = handle.result().get_result_async()
        while not result.done():
            time.sleep(0.01)
        return f'done: {joint} -> {target:.3f}'

    def close(self):
        self.executor_.shutdown()
        self.destroy_node()


def chat(user_text, model='qwen3:8b'):
    client = OpenAI(base_url='http://localhost:11434/v1', api_key='ollama')
    tools = ArmTools()
    messages = [{'role': 'system', 'content': 'You control a UR5e arm. Use the tools.'},
                {'role': 'user', 'content': user_text}]
    for _ in range(8):
        reply = client.chat.completions.create(model=model, messages=messages,
                                               tools=TOOLS, temperature=0)
        msg = reply.choices[0].message
        messages.append(msg)
        if not msg.tool_calls:
            tools.close()
            return msg.content
        for tc in msg.tool_calls:
            result = tools.call(tc.function.name, json.loads(tc.function.arguments))
            messages.append({'role': 'tool', 'tool_call_id': tc.id, 'content': result})
    tools.close()
    return 'step limit'


def main():
    rclpy.init()
    print(chat(input('> ')))
    rclpy.shutdown()
