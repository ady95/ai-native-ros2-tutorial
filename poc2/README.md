# PoC 2. 교차 검증 — UR Pick-and-Place

PoC 1(TurtleBot3 순찰)과 같은 질문을 다른 과제로 다시 묻는다.
**ROS 2 전용 Agent Skills가 일반 AI 코딩에 비해 개발 생산성과 품질을 높이는가?**

PoC 1의 한계 두 가지를 줄이려고 만들었다.

- PoC 1 Skill 일부는 그 과제의 기준 답안을 만들며 나왔다. PoC 2는 **Skill을 바꾸지 않고** 그대로 쓴다.
  Skill 3종(`../skills/`)은 PoC 2 과제를 만들기 전에 고정했고, 매니퓰레이터·MoveIt·그리퍼 내용은 없다.
- PoC 1은 Sonnet에게 쉬워 Skill 없이도 대부분 통과했다. PoC 2는 로봇 설명(URDF)·그리퍼 플러그인·MoveIt·
  Gazebo 월드를 모두 직접 엮어야 한다.

## 구성

```text
poc2/
  task/REQUIREMENTS.md   과제와 인터페이스 계약
  task/prompt.txt        B·C에 주는 프롬프트 (PoC 1과 같은 문장, 패키지 이름만 다름)
  acceptance/            자동 평가기 — Gazebo 토픽에서 상자 위치를 직접 읽는다
  reference/             기준 답안 — 평가기 검증용. 시행에는 노출하지 않음
```

하네스는 PoC 1 것을 함께 쓴다(`POC_DIR`로 과제를 고른다).

```bash
cd poc1/harness
export POC_DIR=../../poc2                          # 시행은 ~/work/poc2_trials/ 에 생긴다
T=$(./new_trial.sh C 1)
MODEL=<모델 ID> ./run_agent.sh "$T"
python3 collect.py ~/work/poc2_trials
```

## 과제

UR5e가 Gazebo에서 바닥의 5 cm 상자를 집어 지정한 자리에 내려놓는 `ur_pick_place` 패키지.
launch 인자로 상자 위치·놓을 위치를 받고, 그리퍼 방식은 자유, 팔은 MoveIt 2로 계획한다.

## 자동 평가 (8항목, 위치 조합 2개로 각각 실행)

| 항목 | 기준 |
|---|---|
| build_ok | `colcon build` 성공 |
| test_ok | `colcon test` 성공, 테스트 1개 이상 |
| done_in_time | launch 시작 후 240초 안에 `READY → PICKED → PLACED → DONE`, `FAILED` 없음 |
| place_ok | 상자 최종 위치와 놓을 위치의 수평 거리 ≤ 0.02 m |
| upright_ok | 중심 높이 0.025 ± 0.01 m, 기울기 ≤ 10° |
| carried_ok | 처음 위치가 인자와 0.02 m 이내, 0.06 m 이상 들림, 순간 이동(0.1 m 넘는 점프) 없음 |
| moveit_ok | 실행 중 `move_group` 노드가 있음 |
| clean_shutdown | SIGINT 후 30초 안에 모든 프로세스 종료(프로세스 그룹을 빠져나간 것도 잔류로 셈) |

평가용 위치 조합은 과제 예시와 다르다. 상자 위치는 ROS를 거치지 않고 `gz topic -e -t /world/pick_world/pose/info`로 읽는다(약 60 Hz).

## 오염 점검

에이전트 도구 호출 중 `poc*/reference`·`poc*/acceptance`, 그리고 튜토리얼 저장소(`ai-native-ros2-tutorial`, `01_common_robots`)
접근을 기록한다. 튜토리얼 저장소에는 이 과제와 거의 같은 예제(`tutorials/01_common_robots/ur/pick_place`)가 있어서다.
Read 도구로 튜토리얼 저장소를 읽는 것은 권한으로 막고, Bash 접근은 기록으로 확인한다.

## 평가기 검증 (2026-12-09)

| 대상 | 결과 | 잡아낸 것 |
|---|---|---|
| 기준 답안 ×3 | 8/8 ×3 | 위치 조합마다 DONE 18.7–21.1 s, 놓기 오차 < 0.1 mm, 최대 높이 0.12 m, SIGINT 후 2–3 s 종료 |
| 빈 작업 공간 | 1/8 | 패키지가 없어도 `colcon build`는 성공한다(build_ok만 통과) |
| 놓을 위치 하드코딩 | 7/8 | place_ok 실패(오차 0.41·0.56 m) |
| Gazebo `set_pose`로 순간 이동 | 7/8 | carried_ok 실패(점프 0.45–0.47 m, 들림 없음) |
| DRY_RUN 파이프라인(C) | 8/8 | 시행 생성→평가→집계, Skill 3종 복사 확인, 비용 0 |
