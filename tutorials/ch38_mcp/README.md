# 38. ROS 2용 MCP Server 구현

37장의 UR5e 도구를 MCP(Model Context Protocol) 서버로 내보냅니다.
Claude Code 같은 MCP 클라이언트와, 로컬 LLM을 쓰는 직접 만든 클라이언트가 **같은 서버**를 씁니다.
37장 폴더(`../ch37_tool_calling`)의 `ros_tools.py`·`tool_schema.py`를 그대로 가져다 씁니다.

| 파일 | 내용 |
|---|---|
| `ros2_mcp_server.py` | MCP 서버(stdio). 기본은 읽기 도구 4개만, `--allow-motion`이면 이동 도구 4개 추가. 감사 기록 미들웨어, 안전 거부 뒤 잠금 |
| `run_server.sh` | MCP 클라이언트가 부르는 실행 파일. ROS 환경을 불러온 뒤 서버를 띄운다 |
| `mcp.json` | `.mcp.json` 형식 예 (경로는 자기 환경에 맞게 고칠 것) |
| `mcp_agent.py` | 로컬 LLM(OpenAI 호환) + MCP 클라이언트 |
| `mcp_bench.py` | 37장 작업 13개를 MCP 경유로 측정 |
| `judge.py` | 다른 클라이언트로 측정할 때 시작 자세 맞추기와 채점 |
| `audit_report.py` | 감사 기록 요약 (클라이언트·도구별 횟수, 거부된 호출, 실행된 이동) |

## 설치

```bash
python3 -m venv --system-site-packages ~/work/mcp_venv     # rclpy를 쓰려면 시스템 패키지 포함
~/work/mcp_venv/bin/pip install -r requirements.txt
```

## 실행

```bash
# 터미널 1: 35장 Gazebo UR5e
ros2 launch multisim_ur sim.launch.py sim:=gz
# 터미널 2: 로컬 LLM 클라이언트 (Ollama)
source /opt/ros/jazzy/setup.bash
~/work/mcp_venv/bin/python mcp_agent.py --model qwen3:8b --ask "제어기 상태 알려 줘"
~/work/mcp_venv/bin/python mcp_agent.py --model qwen3:8b --ask "wrist_3을 0.3 rad 더 돌려 줘" -- --allow-motion
# Claude Code: 저장소 루트에서 (프로젝트 범위 .mcp.json에 저장됨)
claude mcp add -s project ros2 -- bash "$PWD/tutorials/ch38_mcp/run_server.sh" --allow-motion
# 감사 기록 검토
python3 audit_report.py audit.jsonl
```

서버의 stdout은 MCP 메시지 통로입니다. 서버 코드에서 `print()`로 stdout에 쓰면 연결이 깨집니다.
MCP 클라이언트는 기본적으로 환경 변수를 거의 넘기지 않으므로, `run_server.sh`처럼 ROS 환경을 직접 불러와야 합니다.

`--allow-motion`은 시뮬레이터에서만 쓰세요. 실제 로봇에는 39장의 검증 계층과 독립 안전 정지가 필요합니다.

## 실측 요약 (RTX 3090 서버, 2026-12)

37장 작업 13개를 MCP 경유로. Claude Code는 1회, 로컬 모델은 3회씩.

| 에이전트 | 통과 |
|---|---|
| Claude Code 2.1.329 (Claude Opus 5.5) | 13/13 |
| qwen3:8b · qwen3.5:9b · qwen3.5:4b | 각 36/39 (모두 "그리퍼를 열어 줘"에 관절을 돌리고 열렸다고 답함) |
| llama3.1:8b | 30/39 |

stdio 서버는 연결마다 새로 뜨므로 `--lock-s` 잠금도 연결 하나 안에서만 유지됩니다.
