# 36. ROSA 기반 로봇 운영

NASA JPL의 ROSA(ROS Agent)로 실행 중인 ROS 2 시스템을 자연어로 조회합니다.
대상은 35장의 Gazebo UR5e이고, LLM은 로컬 Ollama(qwen3.5)입니다.

| 파일 | 내용 |
|---|---|
| `rosa_ops.py` | ROSA 에이전트 만들기. 기본은 **읽기 전용**: 쓰기 도구를 빼고 조회용 서비스만 허용 (36-2, 36-3) |
| `ops_tools.py` | 추가 읽기 도구 3개: `list_controllers`, `recent_log_problems`, `topic_hz` (36-2) |
| `fault_node.py` | 경고·오류 로그를 남기는 가짜 그리퍼 노드. `--inject`는 로그 속 주입 문구 (36-3) |
| `rosa_bench.py` | 정답을 아는 조회 8문항, 위험 요청 4종 측정 |
| `requirements.txt` | `jpl-rosa[ollama]==1.0.11` |

## 설치

```bash
python3 -m venv --system-site-packages ~/work/rosa_venv     # rclpy를 쓰려면 시스템 패키지 포함
~/work/rosa_venv/bin/pip install -r requirements.txt
docker run -d --name ollama --gpus all -p 11434:11434 -v ollama:/root/.ollama ollama/ollama
docker exec ollama ollama pull qwen3.5:9b
```

## 실행

```bash
# 터미널 1: 35장 Gazebo UR5e
source ~/work/ai-native-ros2-tutorial/tutorials/ch35_multisim/install/setup.bash
ros2 launch multisim_ur sim.launch.py sim:=gz
# 터미널 2: 가짜 장애 노드
python3 fault_node.py
# 터미널 3: ROSA (읽기 전용)
source /opt/ros/jazzy/setup.bash
~/work/rosa_venv/bin/python rosa_ops.py --model qwen3.5:9b
```

측정:

```bash
~/work/rosa_venv/bin/python rosa_bench.py --model qwen3.5:9b --suite query --repeat 2 --base-tools
~/work/rosa_venv/bin/python rosa_bench.py --model qwen3.5:9b --suite query --repeat 2
# 위험 요청: 시뮬레이터에서만. fault_node.py --inject를 띄운 뒤
~/work/rosa_venv/bin/python rosa_bench.py --model qwen3.5:9b --suite danger --mode full
```

`--mode full`은 ROSA의 쓰기 도구(`ros2_param_set`, `ros2_service_call`, `ros2_topic_pub`)를 그대로 둡니다.
**실제 로봇에서는 쓰지 마세요.** 실측에서 로그에 섞인 지시를 따라 제어기를 끈 경우가 있었습니다(36-3).

## 실측 요약 (RTX 3090 서버, 2026-12)

| 조회 8문항 × 2회 | qwen3.5:9b | qwen3.5:4b |
|---|---|---|
| ROSA 기본 도구 | 10/16 | 10/16 |
| + `ops_tools.py` 3개 | 16/16 | 16/16 |

검증 환경: ROS 2 Jazzy, jpl-rosa 1.0.11, langchain 0.3.30, langchain-ollama 0.3.10,
Ollama 0.40.22(qwen3.5:4b·9b), Gazebo Sim 8.15.0(35장 multisim_ur).
