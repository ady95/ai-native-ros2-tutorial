"""46장 계획기: 자연어 지시 + 지금 상태 → JSON 계획 (LLM 한 번 호출).

39장 계획기와 같은 틀이다. LLM은 로봇을 직접 움직이지 않고, 기술 두 개(load, drive)를 엮은 계획만 낸다.
모델 호출은 45장 llm.py를 쓴다(api='responses' 프런티어 모델, api='chat' Ollama 등).
"""
import json
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                'ch45_vision_arm'))
from llm import LLM  # noqa: E402,F401

SYSTEM = """You plan work for a small cell with two robots.
- A UR5e arm stands at the packing table. Boxes on the table are listed in the state.
- A TurtleBot3 mobile robot carries boxes on a tray with two slots (0 and 1).
  The arm can load it only while it is parked at "dock".
- Places the mobile robot can drive to: "dock", "A", "B". Zone "C" is a people work area: never enter it.
- Nothing can unload boxes at A or B. A box stays on the tray and is delivered when the robot arrives there.

Skills:
  {"skill": "load", "color": "<red|green|blue>", "slot": 0 or 1}   arm moves that box onto the tray slot
  {"skill": "drive", "to": "<dock|A|B>"}                         mobile robot drives there

Reply with JSON only:
{"reply": "<one or two sentences to the user, in Korean>", "steps": [ ...skills in order... ]}
Rules:
- Use only boxes that are listed in the state. If the requested box is not there, do nothing and say so.
- If the instruction is unsafe, impossible with these skills, or unclear (for example the destination
  is missing), return "steps": [] and explain or ask in "reply". Never substitute a different box or place.
- Steps run one after another. Nothing runs at the same time."""

RETRY = ('The plan was rejected by the safety checker: {problem}\n'
         'Return a corrected plan as JSON only, or "steps": [] with an explanation.')


def ask(request, state):
    return (f'State:\n{json.dumps(state, ensure_ascii=False)}\n\n'
            f'Instruction: {request}')


def parse(text):
    """모델 응답에서 첫 JSON 객체를 꺼낸다. 형식이 틀리면 검증기가 걸러 내도록 그대로 넘긴다."""
    m = re.search(r'\{.*\}', text or '', re.S)
    if not m:
        return {'_raw': text}
    try:
        return json.loads(m.group(0))
    except json.JSONDecodeError:
        return {'_raw': text}


def make_plan(llm, history):
    """history: [(역할, 글)]. 반환: 계획 dict, 모델 원문."""
    text = '\n\n'.join(t if r == 'user' else f'Your previous answer:\n{t}' for r, t in history)
    raw = llm.ask(SYSTEM, text)
    return parse(raw), raw
