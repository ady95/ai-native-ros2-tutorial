#!/usr/bin/env bash
# MCP 클라이언트(Claude Code 등)가 부르는 실행 파일. ROS 환경을 불러온 뒤 서버를 띄운다.
# stdout은 MCP 통로이므로 setup.bash의 출력도 stderr로 돌린다.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash >&2
[ -f "$HERE/../ch35_multisim/install/setup.bash" ] && source "$HERE/../ch35_multisim/install/setup.bash" >&2
PY="${MCP_PYTHON:-$HOME/work/mcp_venv/bin/python}"
exec "$PY" "$HERE/ros2_mcp_server.py" "$@"
