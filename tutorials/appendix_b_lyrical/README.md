# 부록 B. Jazzy에서 Lyrical로 옮기기

이 책의 코드를 ROS 2 Lyrical(Ubuntu 26.04, Gazebo Jetty)에서 빌드·실행해 보는 도구입니다.
이미지는 부록 A의 Dockerfile을 `ROS_DISTRO=lyrical`로 빌드해서 씁니다.

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/appendix_a_jammy
docker build -t book-ros:lyrical --build-arg ROS_DISTRO=lyrical .
./run.sh --image book-ros:lyrical tutorials/appendix_b_lyrical/build_all.sh
cat ../appendix_b_lyrical/results_lyrical/summary.csv
```

`build_all.sh`는 저장소의 작업 공간(32개)을 하나씩 `/tmp`에 복사해 빌드하고,
`results_<배포판>/summary.csv`에 `작업 공간,결과,초,경고 수`를 남깁니다. 원본 폴더에는 `build/`가 생기지 않습니다.

## 실측 요약 (2026-12)

| 항목 | Jazzy | Lyrical |
|---|---|---|
| 작업 공간 빌드 | 32/32 | 32/32 (경고: `tests_require`, CMake 최소 버전) |
| 4장 점검 로봇 | 3/3 | 3/3 (수정 후) |
| Nav2 목표 4곳 | 4/4 | 4/4 |
| MoveIt 2 계획 7개 | 7/7 | 7/7 (수정 후) |

Lyrical에서 고친 것 (Jazzy에서도 동작 확인):

- 스포너에 `--param-file <controllers.yaml>` 추가 — Lyrical은 gz_ros2_control `<parameters>`·`ros2_control_node` 설정을 제어기 노드로 넘기지 않음
- `static_transform_publisher`를 `--frame-id`/`--child-frame-id` 인자로
- Dockerfile에 `apt-get upgrade` — 묵은 기반 이미지에서 `symbol lookup error`

18장 `mock_arm.launch.py`, 35장 `sim.launch.py`는 같은 구조라 Lyrical에서는 스포너에 `--param-file`이 필요합니다(저장소는 Jazzy판 유지).
