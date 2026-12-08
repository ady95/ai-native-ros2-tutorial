# ROS 2 Agent Skills

AI 코딩 에이전트(Claude Code 등)가 ROS 2 Jazzy 개발에서 자주 막히는 지점을 정리한 Skill입니다.
모두 이 저장소의 실측(Headless Gazebo, Nav2, MoveIt 2)에서 실제로 겪은 문제에서 나왔습니다.

| Skill | 다루는 것 |
|---|---|
| `ros2-workspace-setup` | 셸 환경(conda·zsh·`set -u`), 패키지 골격, colcon build/test, 대기형 CLI에 timeout |
| `ros2-simulation-testing` | Headless Gazebo, GUI를 강제하는 공식 launch 우회, use_sim_time, 센서 QoS, 프로세스 그룹 실행·종료 |
| `ros2-nav2-integration` | nav2_bringup 직접 구성, AMCL 초기 위치, BasicNavigator 함정, LaserScan 각도 정규화 |

## 쓰는 법

Claude Code는 작업 공간의 `.claude/skills/<이름>/SKILL.md`를 자동으로 읽어 필요할 때 씁니다.

```bash
mkdir -p <작업 공간>/.claude/skills
cp -r skills/* <작업 공간>/.claude/skills/
```

## 효과 측정

Skill이 실제로 도움이 되는지는 `poc1/`에서 Skill이 없는 에이전트(B)와 있는 에이전트(C)를 같은 과제로 비교합니다.

## 앞으로 추가할 Skill

`ros2-package-design`, `ros2-node-development`, `ros2-urdf-generation`, `ros2-system-debugging`,
`ros2-moveit-integration`, `ros2-ai-integration`, `ros2-safety-validation`, `ros2-simulator-adapter`
