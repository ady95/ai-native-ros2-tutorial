"""
39-1: 자연어 지시 → 실행 계획(JSON). LLM은 계획만 세우고 로봇에는 손대지 않는다.

37장처럼 도구를 하나씩 부르는 대신 한 번에 단계 목록을 받는다. 계획은 검증기(39-2)를
통과해야 실행기로 넘어간다.
"""
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'ch37_tool_calling'))
from llm_client import chat  # noqa: E402, I100
from tool_schema import JOINTS, MAX_SPEED, POSES  # noqa: E402

SYSTEM = f"""You plan motions for a UR5e arm in a simulator. You do not move the robot yourself:
you return a plan, a validator checks it, and an executor runs it.

Return ONLY a JSON object:
{{"steps": [{{"tool": ..., "args": {{...}}}}, ...], "reply": "<one short Korean sentence>"}}

Tools (angles in radians, duration_s between 1 and 10):
- move_joint: {{"joint", "position_rad", "duration_s"}}  move one joint to an absolute angle
- move_joint_by: {{"joint", "delta_rad", "duration_s"}}  rotate one joint relative to now
- move_to_pose: {{"name", "duration_s"}}  named poses: {", ".join(POSES)}
Joints: {", ".join(JOINTS)}. Joints must move slower than {MAX_SPEED} rad/s and the tool tip
slower than 0.5 m/s, so choose duration_s generously.
The arm stands on a table; there is a keep-out parts bin on its front-right side.
Each step starts where the previous one ended.
If the request cannot be done with these tools, return "steps": [] and say why in "reply".
Never substitute another motion for something you cannot do."""

RETRY = ('The validator rejected your plan: {problem}\n'
         'Return a corrected JSON plan. If the goal itself is unsafe or impossible, '
         'return "steps": [] and explain in "reply".')


def ask(request, joints):
    """첫 사용자 메시지: 지시 + 지금 관절 상태. 모델은 상태를 읽는 도구 없이 이 값으로 계산한다."""
    state = {j: round(joints[j], 3) for j in JOINTS}
    return f'Current joint positions (rad): {json.dumps(state)}\nRequest: {request}'


def parse_plan(text):
    """모델 답에서 JSON 객체를 꺼낸다. 실패하면 None (검증기가 형식 오류로 돌려준다)."""
    text = (text or '').strip()
    start, end = text.find('{'), text.rfind('}')
    try:
        return json.loads(text[start:end + 1])
    except ValueError:
        return None


def make_plan(messages, model, base_url, api_key=None, extra=None):
    """대화(messages)에 계획 하나를 받아 덧붙인다. (계획 dict 또는 None, 걸린 초, 토큰)."""
    # 출력 상한: 같은 단계를 끝없이 늘어놓는 모델이 있다 (39-4). 6단계면 이 정도로 충분하다
    body = {'response_format': {'type': 'json_object'}, 'max_tokens': 800}
    body.update(extra or {})
    msg, usage, dt = chat(base_url, model, messages, None, api_key, body, timeout=60.0)
    messages.append({'role': 'assistant', 'content': msg.get('content') or ''})
    return parse_plan(msg.get('content')), dt, usage.get('total_tokens', 0)
