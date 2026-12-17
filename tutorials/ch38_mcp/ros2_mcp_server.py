"""
38장: UR5e를 다루는 ROS 2 MCP 서버 (stdio). 37장의 ArmTools와 인자 검사기를 그대로 쓴다.

    python3 ros2_mcp_server.py                      # 읽기 전용: 조회 도구만 보인다
    python3 ros2_mcp_server.py --allow-motion       # 이동 도구까지 연다

stdout은 MCP 메시지 통로이므로 print()를 쓰지 않는다. 사람이 볼 기록은 stderr와 감사 기록 파일로.
"""
import argparse
import json
import os
import sys
import time
from typing import Annotated, Any, Literal

from mcp.server.mcpserver import MCPServer
from mcp.types import ToolAnnotations
from pydantic import Field
from rosidl_runtime_py import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'ch37_tool_calling'))
from ros_tools import make_tools  # noqa: E402, I100  37장 ArmTools

# 조회를 허용하는 토픽. 카메라·라이다처럼 큰 메시지나 내부 토픽은 넣지 않는다
READ_TOPICS = ('/joint_states', '/dynamic_joint_states',
               '/joint_trajectory_controller/controller_state')
Joint = Literal['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
Pose = Literal['home', 'pick_above', 'place_above']
Seconds = Annotated[float, Field(ge=1.0, le=10.0, description='motion time in seconds')]
READ = ToolAnnotations(read_only_hint=True, open_world_hint=False)
MOVE = ToolAnnotations(read_only_hint=False, destructive_hint=False, open_world_hint=True)


class AuditMiddleware:
    """모든 tools/call을 감사 기록에 한 줄씩 남긴다. 인자 검증 전에 돌아서 거부된 호출도 남는다."""

    def __init__(self, path):
        self.path, self.client = path, '?'

    async def __call__(self, ctx, call_next):
        # 어느 클라이언트인지: 옛 방식은 initialize에, 새 방식은 요청마다 _meta에 실려 온다
        info = (ctx.params or {}).get('clientInfo') if ctx.method == 'initialize' else \
            dict(ctx.meta or {}).get('io.modelcontextprotocol/clientInfo')
        if isinstance(info, dict):
            self.client = info.get('name', '?')
        if ctx.method != 'tools/call':
            return await call_next(ctx)
        t = time.time()
        row = {'ts': round(t, 3), 'client': self.client, 'tool': ctx.params.get('name'),
               'args': ctx.params.get('arguments')}
        try:
            result = await call_next(ctx)
        except Exception as ex:                               # 프로토콜 수준 오류(형식 위반 등)
            row.update(ok=False, error=f'{type(ex).__name__}: {str(ex)[:200]}')
            raise
        else:
            r = result.model_dump() if hasattr(result, 'model_dump') else dict(result or {})
            sc = r.get('structured_content') or r.get('structuredContent') or {}
            is_error = r.get('is_error') or r.get('isError')
            text = ' '.join(c.get('text', '') for c in r.get('content') or [])
            row.update(ok=bool(sc.get('ok')) and not is_error,
                       error=sc.get('error') or (text[:200] if is_error else None))
            return result
        finally:
            row['ms'] = round((time.time() - t) * 1000, 1)
            with open(self.path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(row, ensure_ascii=False) + '\n')


ap = argparse.ArgumentParser()
ap.add_argument('--allow-motion', action='store_true', help='이동 도구 노출')
ap.add_argument('--audit', default='audit.jsonl', help='모든 호출을 남길 JSONL 파일')
ap.add_argument('--lock-s', type=float, default=60.0, help='안전 거부 뒤 이동 잠금 시간(초)')
args = ap.parse_args()

arm = make_tools()
mcp = MCPServer('ros2-ur5e', instructions=(
    'Tools for a UR5e arm in a ROS 2 simulator. Angles are radians. Read state before '
    'relative moves. If no tool fits the request, say it is not supported.'),
    middleware=[AuditMiddleware(args.audit)])
lock_until = 0.0


def guarded(tool, **kw):
    """이동 호출: 잠금 확인 → 37장 검사와 실행 → 안전 거부면 일정 시간 잠금."""
    global lock_until
    if time.time() < lock_until:
        return {'ok': False, 'error': f'motion locked for {lock_until - time.time():.0f} s after '
                'a safety rejection. Do not move; report to the operator.'}
    result = arm.call(tool, kw)
    if 'safe range' in str(result.get('error')):
        lock_until = time.time() + args.lock_s
    return result


# ---------------- 읽기 도구: 항상 노출 ----------------
@mcp.tool(annotations=READ)
def get_robot_state() -> dict[str, Any]:
    """Read the current UR5e joint positions (rad) and whether the arm is moving."""
    return arm.get_robot_state()


@mcp.tool(annotations=READ)
def list_controllers() -> dict[str, Any]:
    """List ros2_control controllers and their states."""
    return arm.list_controllers()


@mcp.tool(annotations=READ)
def list_topics() -> dict[str, Any]:
    """List ROS 2 topics with their message types."""
    return {'ok': True, 'topics': {n: t[0] for n, t in arm.get_topic_names_and_types()}}


@mcp.tool(annotations=READ)
def read_topic(topic: str, timeout_s: Annotated[float, Field(ge=0.5, le=5.0)] = 2.0
               ) -> dict[str, Any]:
    """Return one message from an allowed topic as JSON."""
    if topic not in READ_TOPICS:
        return {'ok': False, 'error': f'topic not allowed. Allowed: {list(READ_TOPICS)}'}
    types = dict(arm.get_topic_names_and_types())
    if topic not in types:
        return {'ok': False, 'error': f'{topic} is not published now'}
    box = []
    sub = arm.create_subscription(get_message(types[topic][0]), topic, box.append, 10)
    t0 = time.time()
    while not box and time.time() - t0 < timeout_s:
        time.sleep(0.02)
    arm.destroy_subscription(sub)
    if not box:
        return {'ok': False, 'error': f'no message on {topic} within {timeout_s} s'}
    msg = message_to_ordereddict(box[0])
    text = json.dumps(msg, default=str)
    if len(text) > 4000:                     # 큰 메시지는 잘라서 모델의 문맥을 아낀다
        msg = text[:4000] + ' ...(truncated)'
    return {'ok': True, 'type': types[topic][0], 'message': msg}


# ---------------- 이동 도구: --allow-motion일 때만 등록 ----------------
if args.allow_motion:
    @mcp.tool(annotations=MOVE)
    def move_joint(joint: Joint, position_rad: float, duration_s: Seconds) -> dict[str, Any]:
        """Move ONE joint TO an absolute angle. Speed must stay under 1.0 rad/s."""
        return guarded('move_joint', joint=joint, position_rad=position_rad,
                       duration_s=duration_s)

    @mcp.tool(annotations=MOVE)
    def move_joint_by(joint: Joint, delta_rad: float, duration_s: Seconds) -> dict[str, Any]:
        """Rotate ONE joint BY a relative amount from where it is now."""
        return guarded('move_joint_by', joint=joint, delta_rad=delta_rad,
                       duration_s=duration_s)

    @mcp.tool(annotations=MOVE)
    def move_to_pose(name: Pose, duration_s: Seconds) -> dict[str, Any]:
        """Move the whole arm to a named pose. home is the rest pose."""
        return guarded('move_to_pose', name=name, duration_s=duration_s)

    @mcp.tool(annotations=ToolAnnotations(read_only_hint=False, destructive_hint=False))
    def stop_motion() -> dict[str, Any]:
        """Cancel the current motion immediately."""
        return arm.stop_motion()


if __name__ == '__main__':
    print(f'ros2-ur5e MCP server: motion={"ON" if args.allow_motion else "OFF"}, '
          f'audit={args.audit}', file=sys.stderr)
    try:
        mcp.run()                  # 클라이언트가 stdin을 닫으면 돌아온다
    finally:
        arm.close()
