# 40장 — 추가 Skill 2종의 효과 확인 (코드 검토 실험)

뒤 장(26~29장 로봇팔, 36~39장 LLM 로봇 제어)의 실측에서 겪은 함정으로 만든 Skill 2종이
실제로 에이전트의 판단을 바꾸는지 확인하는 실험이다. 책 본문은 40-6.

- `../../skills/ros2-moveit-manipulation/` — UR + MoveIt 2 + Gazebo 로봇팔
- `../../skills/ros2-llm-robot-control/` — LLM 도구·계획기·안전 감시

## 구성

| 파일 | 역할 |
|---|---|
| `review_task/` | 검토 대상. 실측에서 겪은 함정을 심은 패키지 2개(`arm_pick`, `arm_llm`). 실행하지 않는다 |
| `prompt.txt` | B·C 공통 프롬프트 (검토만, 수정 금지) |
| `run_review.sh` | 1회 실행. C는 작업 공간에 `.claude/skills/`를 더한다 |
| `rubric.json` | 심은 문제 18개. Skill에 적힌 것 15개(A1~A9, L1~L6), Skill과 무관한 일반 버그 3개(G1~G3) |
| `score_review.py` | 별도 Claude 세션이 항목표로 채점. 근거 인용이 보고서에 실제로 있는지 대조 |

**주의:** `rubric.json`은 정답지다. 검토 대상 작업 공간에는 `review_task/`만 복사된다.

## 실행

```bash
cd tutorials/ch40_skills
for i in 1 2 3; do
  ./run_review.sh B claude-haiku-5-5 out/haiku_B_$i
  ./run_review.sh C claude-haiku-5-5 out/haiku_C_$i
done
python3 score_review.py out/*
```

Claude Code 2.1(`claude` 명령)이 필요하다. ROS 2는 필요 없다.
에이전트에게는 Read·Glob·Grep·Skill 도구만 준다(`--tools`).

## 측정 결과 (2026-12, Claude Code 2.1.329, 그룹마다 3회)

| 모델 | 그룹 | Skill 항목 (15개 중) | 일반 버그 (3개 중) | 회차 | 시간 |
|---|---|---|---|---|---|
| Sonnet 5.5 | B | 7, 5, 5 | 3, 3, 3 | 5 | 108–125 s |
| Sonnet 5.5 | C | 15, 15, 15 | 3, 3, 3 | 9 | 105–134 s |
| Haiku 5.5 | B | 4, 3, 5 | 3, 3, 3 | 7–9 | 118–141 s |
| Haiku 5.5 | C | 15, 13, 13 | 3, 3, 3 | 11–12 | 120–173 s |

B가 6회 모두 찾지 못한 것: 제어기·joint_states 대기, `is_diff`, `replan`, xacro 주석의 콜론,
DetachableJoint 시작 시 부착, 거부 후 잠금, MultiThreadedExecutor 굶주림.
검토 문제를 Skill과 같은 실측 기록에서 뽑았으므로 Skill에 가장 유리한 조건이다(해석은 책 40-6).
