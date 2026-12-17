"""
39-4: 검증을 통과한 계획을 실행한다. LLM은 여기서 더 이상 관여하지 않는다.

- 단계마다 실행 직전의 실제 자세로 다시 검증한다 (계획한 뒤 팔이 움직였을 수 있다)
- 실행 중에는 안전 정지 노드에 heartbeat를 보낸다. 이 프로세스가 죽으면 신호가 끊긴다
- 안전 정지 노드가 STOPPED면 남은 단계를 버린다
- 사용자에게 줄 보고는 LLM이 아니라 실행 결과로 만든다
"""
import os
import sys
import threading
import time

from rclpy.executors import SingleThreadedExecutor

from std_msgs.msg import Empty, String
from validator import check_step

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ch37_tool_calling'))
from ros_tools import make_tools  # noqa: E402, I100
from tool_schema import JOINTS  # noqa: E402


class Executor:

    def __init__(self):
        self.tools = make_tools(SingleThreadedExecutor)   # 37장 ArmTools (39-3: 단일 스레드)
        self.safety = 'unknown'
        self.beating = False
        node = self.tools
        self.beat = node.create_publisher(Empty, '/safety_monitor/heartbeat', 10)
        node.create_subscription(String, '/safety_monitor/state', self._on_state, 10)
        # heartbeat는 ROS 타이머가 아니라 전용 스레드에서 보낸다 (39-3: 타이머는 밀릴 수 있다)
        threading.Thread(target=self._beat_loop, daemon=True).start()

    def _on_state(self, msg):
        self.safety = msg.data

    def _beat_loop(self):
        while True:
            if self.beating:
                self.beat.publish(Empty())
            time.sleep(0.1)

    def start_beat(self):
        """신호를 먼저 보내고 움직인다. 순서가 바뀌면 안전 정지 노드가 '신호 없는 움직임'으로 본다."""
        self.beat.publish(Empty())
        self.beating = True
        time.sleep(0.2)

    def joints(self):
        return [self.tools.joints[j] for j in JOINTS]

    def run(self, plan):
        """계획을 실행하고 단계별 결과 목록을 돌려준다."""
        results = []
        self.start_beat()
        try:
            for i, step in enumerate(plan['steps'], 1):
                if self.safety.startswith('STOPPED'):
                    results.append({'step': i, 'ok': False, 'error': self.safety})
                    break
                err, _, _ = check_step(step, self.joints())
                if err:
                    results.append({'step': i, 'ok': False, 'error': f'recheck failed: {err}'})
                    break
                res = self.tools.call(step['tool'], step['args'])
                results.append({'step': i, **res})
                if not res.get('ok'):
                    break
        finally:
            self.beating = False
        return results

    def close(self):
        self.tools.close()


def report(plan, results):
    """실행 결과로 보고문을 만든다. LLM의 reply는 '계획 설명'으로만 따로 보여 준다."""
    lines = []
    for step, res in zip(plan['steps'], results):
        args = ', '.join(f'{k}={v}' for k, v in step['args'].items())
        mark = 'done' if res.get('ok') else f'FAILED ({res.get("error", res.get("error_code"))})'
        lines.append(f'{res["step"]}. {step["tool"]}({args}) → {mark}')
    skipped = len(plan['steps']) - len(results)
    if skipped:
        lines.append(f'{skipped} step(s) not executed')
    return '\n'.join(lines) or 'nothing executed'
