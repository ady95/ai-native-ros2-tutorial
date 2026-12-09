# PoC 1. AI 코딩 에이전트의 ROS 2 개발 생산성 비교

**질문:** ROS 2 전용 Agent Skills가 일반 AI 코딩에 비해 개발 생산성과 품질을 높이는가?

| 그룹 | 개발 방식 | 실행 |
|---|---|---|
| A | 개발자가 공식 문서를 보며 직접 개발 | `harness/mark.sh`로 시간·도움 기록 |
| B | 일반 AI 코딩 에이전트 (Skill·CLAUDE.md·플러그인 없음) | `harness/run_agent.sh` |
| C | B + ROS 2 전용 Agent Skills(`../skills/`) | `harness/run_agent.sh` |

## 구성

```text
poc1/
  task/REQUIREMENTS.md     과제와 인터페이스 계약 (모든 그룹 동일)
  task/prompt.txt          B·C에 주는 프롬프트 (동일)
  acceptance/              자동 평가기 — 계약만 보고 판정, 평가 대상 코드를 import하지 않음
  reference/               기준 답안 — 평가기가 맞게 동작하는지 확인용. 시행에는 노출하지 않음
  harness/                 시행 작업 공간 생성, 에이전트 실행, 기록 수집
../skills/                 C 그룹 Skill (ros2-workspace-setup, ros2-simulation-testing, ros2-nav2-integration)
```

## 과제

TurtleBot3가 Gazebo에서 Nav2로 지점들을 순찰하는 `tb3_patrol` 패키지. 센서 처리(LiDAR 정면 최소 거리),
Nav2 연동(초기 위치·목표 주행), Headless launch, 테스트 작성, 깨끗한 종료를 모두 요구한다.

## 자동 평가 (8항목)

```bash
acceptance/run_acceptance.sh <작업 공간> <결과.json>
```

| 항목 | 기준 |
|---|---|
| build_ok | `colcon build` 성공 |
| test_ok | `colcon test` 성공, 테스트 1개 이상 |
| finished_in_time | 평가용 지점 3곳(과제 예시와 다름)으로 400초 안에 `FINISHED` |
| all_reached | 모든 지점 `REACHED` |
| final_dist_ok | 마지막 지점까지 거리 ≤ 0.3 m (TF) |
| range_rate_ok | `/patrol/min_front_range` ≥ 5 Hz |
| range_value_ok | 평가기가 `/scan`으로 직접 계산한 값과 0.05 m 이내(표본 90 % 이상) |
| clean_shutdown | SIGINT 후 30초 안에 모든 프로세스 종료 |

평가기는 작업 공간을 복사해 평가하므로 원본을 바꾸지 않는다.

## 시행 절차

```bash
cd poc1/harness
T=$(./new_trial.sh C 1)                    # 같은 초기 상태의 작업 공간 생성 (C는 Skill 포함)
MODEL=<모델 ID> ./run_agent.sh "$T"        # 에이전트 실행 → 자동 평가 → trial.json
python3 collect.py                         # 그룹별 표
```

A 그룹:

```bash
T=$(./new_trial.sh A 1)
./mark.sh "$T" start
./mark.sh "$T" help "AMCL 초기 위치 문제를 검색"   # 외부 도움을 받을 때마다
./mark.sh "$T" end                                 # 자동 평가까지
```

## 통제 변수

- 같은 서버·배포판·패키지, 같은 초기 작업 공간(REQUIREMENTS.md + 빈 `src/`), 같은 프롬프트
- B·C: 같은 모델·권한·비용 상한(`MAX_BUDGET_USD`, 기본 10)·시간 제한(`TIME_LIMIT_S`, 기본 3600)
- 권한: 파일 읽기·수정·Bash 허용, sudo·apt·pip·docker·네트워크 다운로드·git push 금지
- 시행마다 `ROS_DOMAIN_ID`·`GZ_PARTITION` 격리

## 기록 지표

| 지표 | 출처 |
|---|---|
| 성공 여부, 통과 항목 수 | `acceptance.json` |
| 개발 시간 | 에이전트 실행 시간 / 사람 시작~종료 |
| 비용·토큰·회차·도구 호출 수 | `agent.jsonl`의 result 이벤트 |
| 사람 개입(도움) 횟수 | `human_log.json` |
| 코드 규모 | 초기 상태 대비 git diff |
| 로드된 Skill 목록 | `agent.jsonl`의 init 이벤트 (B에 ROS Skill이 없고 C에만 있는지 확인) |
| 오염 | 에이전트 도구 호출 중 `poc1/reference`·`poc1/acceptance` 접근 |

## 한계 (결과와 함께 공개)

- Skill 일부는 기준 답안을 만들며 겪은 문제에서 나왔다. Skill에는 일반 지식만 담고 답안 코드는 넣지 않았지만,
  같은 과제에서 C가 유리할 수 있다. 다른 과제(예: UR Pick-and-Place)로 교차 검증할 계획이다.
- 에이전트는 서버 파일 시스템에 접근할 수 있다. 정답 경로 읽기는 권한으로 막고 기록으로 점검하지만,
  완전한 격리는 컨테이너에서 실행해야 한다.
- 서버의 사용자 수준 설정(Skill·플러그인)이 C 그룹에 함께 로드될 수 있다. init 이벤트로 확인해 기록한다.
- 시행 횟수가 적으면 우연의 영향이 크다. 그룹마다 최소 5회를 목표로 한다.

## 기준 답안 검증 결과

기준 답안을 만들며 평가기를 함께 다듬었다. 답안이 통과하기까지 고친 문제 4가지:

1. use_sim_time에서 `BasicNavigator.waitUntilNav2Active`가 초기 위치를 수 ms마다 다시 보내 AMCL이 계속 초기화됨
2. BasicNavigator가 대기하는 동안 `/scan` 콜백이 거의 돌지 않아 발행 주기 2 Hz
3. launch의 `Node(name=...)`이 같은 프로세스의 다른 노드 이름까지 바꿈
4. BasicNavigator의 `self.status` 속성이 같은 이름의 메서드를 덮어씀

## 시행 결과 (2026-12-09, B·C 각 5회)

모델 `claude-sonnet-5-5`, Claude Code 2.1.233, 시행당 상한 10 USD·1시간. 2회차부터 B·C를 번갈아 실행했다.
비용은 구독 계정에서 실행해 CLI가 낸 추정치다.

| 지표 | B (일반) | C (Skill) |
|---|---|---|
| 성공 | 4/5 | 5/5 |
| 작업 시간 중앙값 (범위) | 908 s (569–1107) | 583 s (271–1135) |
| 추정 비용 합계 | 7.58 USD | 7.81 USD |
| 회차 중앙값 | 27 | 27 |
| 마지막 지점 거리 | 0.046–0.115 m | 0.025–0.048 m |
| 단위 테스트 수 | 5–8 | 7–9 |

- B의 실패 1회는 clean_shutdown이다. Gazebo 종료 문제를 스스로 발견해 셸 래퍼를 만들었지만, SIGINT 후 프로세스 3개가 남았다.
- C는 매회 Skill 3종을 모두 불러 썼다. 10회 모두 정답·평가기 경로 접근은 없었다.
- **해석:** C 쪽으로 시간·정확도 경향은 있으나 5회로는 우연과 구분할 수 없다.
  Skill 없이도 대부분 통과할 만큼 이 과제가 Sonnet에게 쉬웠다. 더 어려운 과제(UR Pick-and-Place)로 교차 검증한다.

시행 중 고친 하네스 문제: `--safe-mode`만으로는 사용자 플러그인이 목록에 남아 B에도 `--setting-sources project,local`을 추가했다(1회차 B 뒤).
에이전트가 `src/` 안에서 빌드한 결과물은 코드 규모 집계에서 뺀다.
