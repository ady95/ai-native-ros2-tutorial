# 44. AI 기반 자율주행 물류 로봇

TurtleBot3가 집하 지점 P에서 물품을 VLM(qwen3.5:4b, Ollama)으로 분류하고, Nav2로 종류별 구역에 배송합니다.
사람은 요구 명세·개발 도구·평가기만 만들고, 임무 패키지 `logistics_mission`은 Claude Code 에이전트가 만듭니다.

| 폴더·파일 | 절 | 내용 |
|---|---|---|
| `task/REQUIREMENTS.md` | 44-1 | 에이전트에게 주는 요구 명세(장소, 토픽 계약, 성공 조건) |
| `task/tools/` | 44-2 | 에이전트용 개발 도구: `dev_stack.sh`(시뮬레이션+Nav2), `place_item.py`(물품 놓기·도착 알림) |
| `task/tools/capture_views.py`, `bench_classifier.py` | 44-3 | 개선 회차에 주는 시험 물품 4종 사진 묶음·재생 평가 도구 |
| `harness/run_agent.sh` | 44-2 | 빈 작업 공간에서 Claude Code를 비대화형으로 실행 |
| `harness/prompt.txt`, `prompt_improve.txt` | 44-2, 44-3 | 첫 구현 지시, 개선 지시 |
| `evaluator/run_eval.sh`, `evaluator.py` | 44-1, 44-3 | 깨끗한 재빌드 → 시나리오 실행 → Gazebo 실제 좌표로 판정, 증거 사진 저장 |
| `evaluator/capture_views.py`, `bench_classifier.py` | 44-3 | 평가 물품 6종 × 18자세 사진 묶음, 분류기 재생 평가 |
| `evaluator/run_aim_eval.sh`, `aim_eval.py` | 44-4 | 조준까지 포함한 평가: 물품 12종의 조준 전·후 사진, 참값 방향, `/cmd_vel_nav`에 섞인 명령 수 |
| `evaluator/scenarios/` | 44-1 | 시나리오 s1, s2(물품 4개씩, 개발 도구에 없는 물품 포함) |
| `reference/` | 44-1, 44-3 | 질문 하나로 분류하는 기준 답안 |
| `agent_runs/a1`, `a2`, `i1` | 44-2, 44-3 | 에이전트가 만든 코드(maintainer 칸만 바꿈) |

## 사용법

VLM 서버(Ollama, `qwen3.5:4b`)가 `VLM_URL`(기본 `http://127.0.0.1:11444`)에 떠 있어야 합니다.

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch44_logistics
harness/run_agent.sh a1                                   # 44-2 구현 (runs/a1/ws)
evaluator/run_eval.sh runs/a1/ws evaluator/scenarios/s1.yaml results/a1_s1
BASE=a1 PROMPT=harness/prompt_improve.txt harness/run_agent.sh i1   # 44-3 개선

python3 evaluator/capture_views.py results/views          # 시뮬레이션만 띄운 상태에서
python3 evaluator/bench_classifier.py simple results/views
python3 evaluator/bench_classifier.py \
  "agent_runs/i1/src/logistics_mission::logistics_mission.classifier.classify_once" results/views

evaluator/run_aim_eval.sh results/aim 0,1,2,3,4,5         # 44-4 조준 전·후 사진 72쌍
python3 evaluator/bench_classifier.py simple results/aim/after
evaluator/run_aim_eval.sh results/conflict conflict       # Nav2 주행 중에 조준하면
```

`results/`와 `runs/`는 저장소에 넣지 않습니다.

## 실측 요약 (2026-12)

| 회차 | 시간·비용 | s1 / s2 | 재생 평가(108장) |
|---|---|---|---|
| 기준 답안 | - | 실패 / 통과 | 91 |
| a1 | 74분, $6.14 | 통과 / 통과 | 95 |
| a2 | 48분, $3.32 | 통과 / 통과 | 105 |
| i1(a1 개선) | 90분 제한 종료, $3.41 | 통과 / 통과 | 103 |

재생 평가는 물품 6종 × 자세 18개(위치 ±10 cm, 방향 ±15도)이며, temperature 0이라 같은 사진의 답은 반복해도 바뀌지 않았습니다.
