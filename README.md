# AI 시대의 ROS 2 따라하기 — 예제 코드

## 책 소개

<img src="cover/book-cover.png" alt="AI 시대의 ROS 2 따라하기 표지" width="280" align="right">

「AI 시대의 ROS 2 따라하기 — AI 코딩 에이전트를 활용한 로봇 시뮬레이션·제어·시스템 통합」의 실습 코드 저장소입니다. AI 시대에 로봇 소프트웨어를 어떻게 설계·개발·검증하고, 다양한 시뮬레이터와 실제 로봇으로 확장할지를 다루는 ROS 2 입문서이며, AI 코딩 에이전트와 함께 로봇 시스템을 설계 → 구현 → 검증 → 운영하는 과정을 직접 따라 합니다.

이 저장소에는 책의 각 장에서 쓰는 ROS 2 패키지, 실행 스크립트, 프롬프트, 측정 도구가 들어 있습니다.

**책 구매**

- YES24: 준비중
- 교보문고: 준비중
- 위키독스: [https://wikidocs.net/book/22344](https://wikidocs.net/book/22344)

<br clear="right">

## 저장소 개요

- 기준 환경: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic(Gazebo Sim 8)
- 공통 로봇: 이동 로봇 TurtleBot3(Waffle Pi), 로봇팔 UR5e
- 모든 기본 실습은 시뮬레이션으로 하며, 화면 없는(Headless) 서버에서도 돌아가도록 구성했습니다
- 이 저장소의 ROS 2 작업 공간 32개는 Jazzy와 Lyrical에서 모두 빌드되는 것을 확인했습니다(부록 B)

## 시작하기

책의 명령은 이 저장소를 `~/work/ai-native-ros2-tutorial`에 받았다고 가정합니다.

```bash
mkdir -p ~/work && cd ~/work
git clone https://github.com/ady95/ai-native-ros2-tutorial.git
cd ai-native-ros2-tutorial/tutorials/00_env_check   # 4장: 설치 확인부터
```

각 폴더의 `README.md`에 그 장의 준비물, 실행 순서, 실측 요약이 있습니다. 책 본문과 함께 보세요.

## 폴더 안내

| 폴더 | 책의 장 |
|---|---|
| `tutorials/00_env_check` | 04. 설치 확인용 점검 로봇 |
| `tutorials/01_common_robots` | 책 공통 로봇(TurtleBot3 + UR) 준비 |
| `tutorials/ch04_docker` | 04. Docker·Dev Container |
| `tutorials/ch05_claude_code` | 05. Claude Code와 ROS 2 개발 환경 |
| `tutorials/ch06_workspace` ~ `ch10_qos` | 06~10. Workspace·Node·Topic·Service·Action·Parameter·Launch·QoS |
| `tutorials/ch11_agent_package` | 11. AI 에이전트로 ROS 2 패키지 개발하기 |
| `tutorials/ch12_urdf` ~ `ch16_virtual_robot` | 12~16. URDF·TF2·시각화·Gazebo·가상 로봇 만들기 |
| `tutorials/ch17_kinematics` ~ `ch20_sensors` | 17~20. 운동학·ros2_control·궤적 제어·센서 |
| `tutorials/ch21_odometry` ~ `ch25_behavior_tree` | 21~25. Odometry·LiDAR·SLAM·Nav2·Behavior Tree |
| `tutorials/ch26_moveit` ~ `ch29_pick_place` | 26~29. MoveIt 2·모션 플래닝·충돌 회피·Pick-and-Place |
| `tutorials/ch30_vision` ~ `ch33_isaac_sim` | 30~33. OpenCV·YOLO·RGB-D·Isaac ROS·Isaac Sim |
| `tutorials/ch34_vlm`, `ch35_multisim` | 34~35. VLM·VLA·프런티어 모델 비교, 멀티 시뮬레이터 |
| `tutorials/ch36_rosa` ~ `ch39_safety` | 36~39. ROSA·Tool Calling·MCP Server·작업 계획과 안전 검증 |
| `tutorials/ch40_skills`, `skills/` | 40. ROS 2 Agent Skills |
| `tutorials/ch41_bag` | 41~42. rosbag2·Foxglove 장애 분석, 시뮬레이션 자동 테스트 |
| `tutorials/ch43_ops` | 43. 성능 측정·Docker 배포·CI |
| `tutorials/ch44_logistics` | 44. 프로젝트: AI 기반 자율주행 물류 로봇 |
| `tutorials/ch45_vision_arm` | 45. 프로젝트: AI 비전 기반 다관절 로봇 |
| `tutorials/ch46_integrated` | 46. 프로젝트: 자연어 지시 기반 통합 로봇 시스템 |
| `tutorials/appendix_a_jammy` | 부록 A. Ubuntu 22.04 장비에서 Jazzy 사용하기 |
| `tutorials/appendix_b_lyrical` | 부록 B. Jazzy에서 Lyrical로 옮기기 |
| `poc1/`, `poc1b/` | PoC 1. AI 코딩 에이전트의 ROS 2 개발 생산성 비교(40장) |

42장은 따로 폴더가 없고 `tutorials/ch41_bag`을 함께 씁니다.

## 준비물

- 대부분의 장은 GPU 없이도 돌아갑니다. 30장 이후 인식·VLM·Isaac 실습은 GPU가 있으면 훨씬 빠르고, 32·33·35장(Isaac)은 NVIDIA GPU가 필요합니다. 장별 사양은 책의 부록 C를 보세요.
- 프런티어 모델을 쓰는 장은 API 키가 필요합니다. 키는 환경 변수(`OPENAI_API_KEY`, 필요하면 `OPENAI_BASE_URL`)로 넘기며, 코드나 저장소에 적지 않습니다. 34·36~39·44~46장은 로컬 모델(Ollama)로 돌리는 방법도 각 장 README에 있습니다.
- `results/`, `build/`, `install/`, `log/`와 rosbag 파일은 실행하면 생기는 결과물이라 저장소에 넣지 않았습니다.

## CI

`.github/workflows/ch43-sim-test.yml`은 43장의 예시입니다. 43장 폴더와 이 시험이 쓰는 41장·24장·공통 로봇 파일이 바뀌어 push되면, GPU 없는 GitHub Actions 러너에서 Gazebo + Nav2 순찰 시험을 돌립니다. Actions 화면에서 직접 실행하며 41-3의 장애를 주입할 수도 있습니다.

## 주의

이 저장소의 안전 감시·검증 코드(39장, 46장 등)는 학습용 소프트웨어 감시자이며, 인증된 안전 기능을 대신하지 않습니다. 실제 로봇에 쓸 때는 하드웨어 비상 정지와 별도의 안전 설계가 필요합니다.
