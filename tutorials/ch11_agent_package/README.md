# 11. AI 에이전트로 ROS 2 패키지 개발하기

책 11장 실습입니다. 계약서(`task/REQUIREMENTS.md`)로 배터리 감시 패키지를 Claude Code에 맡기고, 독립 평가기로 판정합니다.

```text
task/REQUIREMENTS.md         계약서
task/prompt.txt              1회차: 패키지 만들기
task/prompt_regression.txt   2회차: 계약 기반 회귀 테스트 추가 + 코드 정리
task/prompt_flaky.txt        3회차: 간헐 실패 테스트 고치기
run_agent.sh                 에이전트 실행 → 남은 프로세스 정리 → 자동 평가
acceptance/                  평가기: 새 폴더에서 빌드·테스트 후 노드를 띄워 계약 8항목 검사
reference/                   기준 답안(평가기 검증용). 에이전트는 읽지 못하게 막는다
agent_result/                책 실측에서 에이전트가 만든 최종 패키지(아래 참고)
```

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=57
./run_agent.sh ~/work/ch11_trials/t1                               # 1회차
./run_agent.sh ~/work/ch11_trials/t1 task/prompt_regression.txt    # 2회차(같은 작업 공간)
./acceptance/run_acceptance.sh ~/work/ch11_trials/t1               # 평가만 다시
```

주의: Claude Code API 비용이 듭니다(실측 1회 약 0.7~0.9 USD, 상한 `MAX_BUDGET_USD` 기본 2).

평가기 자체 검증: 기준 답안은 10/10, reset이 샘플을 지우지 않는 변형은 9/10(reset 실패),
상태 토픽을 volatile로 바꾼 변형은 5/10으로 걸러진다.

`agent_result/src/`는 책 실측(2026-12, claude-sonnet-5-5)에서 에이전트가 3회에 걸쳐 만든 최종 패키지입니다.
에이전트가 쓴 그대로 두었습니다(독립 평가 10/10, 새 폴더에서 `colcon test` 5회 연속 12/12 통과).
