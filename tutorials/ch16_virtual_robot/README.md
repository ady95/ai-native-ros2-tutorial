# 16. 프로젝트 1: AI 코딩으로 가상 로봇 만들기

요구사항(인터페이스 계약)을 주고 Claude Code가 센서 달린 차동 구동 로봇 패키지 `my_diffbot`을 만들게 한 뒤,
자동 점검으로 완성을 판정합니다.

| 경로 | 내용 |
|---|---|
| `task/REQUIREMENTS.md` | 요구사항과 성공 조건 |
| `task/prompt.txt` | 에이전트에게 주는 프롬프트 |
| `task/CLAUDE.md` | 작업 공간 규칙(Headless, 프로세스 정리, 시뮬레이션 시간) |
| `task/change_prompt.txt` | 2차 요청: 바퀴·LiDAR 변경 + 시뮬레이션 테스트를 `colcon test`에 |
| `example/src/my_diffbot/` | 실측에서 에이전트가 만든 결과(1·2차 요청 후). 자동 점검 9/9 |
| `run_agent.sh` | 새 작업 공간을 만들고 Claude Code 실행 → 남은 프로세스 정리 → 자동 점검 |
| `summarize.py` | 대화 기록(stream-json)에서 턴 수·비용·도구 사용·최종 보고 요약 |
| `acceptance/run_acceptance.sh` | `src/`를 새 폴더에 복사해 빌드·테스트 후 시뮬레이션을 띄워 9개 항목 판정 |
| `acceptance/check_diffbot.py` | 토픽·TF만 보고 판정(평가 대상 코드를 import하지 않음) |

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch16_virtual_robot
./run_agent.sh ~/work/diffbot_ws                 # API 비용 발생(기본 상한 3 USD)
cat ~/work/diffbot_ws/acceptance.json

# 점검만 다시
acceptance/run_acceptance.sh ~/work/diffbot_ws

# 이어서 고치게 하기: 이전 세션 ID와 새 프롬프트 파일
RESUME=<session_id> PROMPT_FILE=task/change_prompt.txt ./run_agent.sh ~/work/diffbot_ws
```

점검기 검증: 04장 점검용 로봇은 토픽 이름만 바꿔 9개 항목을 통과합니다(테스트 개수 조건 제외).

```bash
PKG=env_check_bot \
CHECK_ARGS="--cmd-topic /diff_drive_controller/cmd_vel --odom-topic /diff_drive_controller/odom" \
  acceptance/run_acceptance.sh <env_check_bot이 든 작업 공간>
```

실측(2026-12, claude-sonnet-5-5): 1차 37턴·5.8분·1.71 USD → 9/9, 2차 13턴·5.5분·1.51 USD → 9/9.
고장 주입(DiffDrive `wheel_radius`만 0.07로): `drive`는 통과, `lidar_drive`·`test` 실패 → 7/9.
