# 부록 A. Ubuntu 22.04 장비에서 Jazzy 사용하기

Jazzy는 Ubuntu 24.04용 바이너리만 있으므로, 22.04 장비에서는 컨테이너로 씁니다.
이 폴더의 이미지는 책 실습(Gazebo, ros2_control, Nav2, MoveIt 2, TurtleBot3, UR)을 모두 담습니다.

## 파일

| 파일 | 내용 |
|---|---|
| `Dockerfile` | `osrf/ros:<배포판>-desktop` + 실습 패키지. `ROS_DISTRO` 인자로 Lyrical도 빌드(부록 B) |
| `run.sh` | 저장소를 `/ws`에 마운트하고 컨테이너에서 명령 실행. `--no-gpu`, `--cpus N`, `--x11` |
| `interop.py` | 두 배포판 사이에서 토픽·서비스·액션이 통하는지 확인 |

## 사용법

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/appendix_a_jammy
docker build -t book-ros:jazzy .
./run.sh tutorials/00_env_check/run_check.sh          # 4장 점검 로봇
./run.sh "cd tutorials/00_env_check/stage2 && ./run_nav2.sh amcl"
./run.sh                                              # 대화형 셸
```

GPU를 쓰려면 호스트에 NVIDIA 드라이버와 NVIDIA Container Toolkit이 있어야 합니다.
`run.sh`는 기본으로 `--gpus all`을 붙입니다. GPU가 없는 PC에서는 `--no-gpu`를 주세요.

## 주의

- Dockerfile의 `10_nvidia.json`이 없으면 GPU를 넘겨도 Gazebo 센서가 CPU(llvmpipe)로 렌더링됩니다.
- 화면에 띄우려면 호스트에서 `xhost +local:` 후 `./run.sh --x11 rviz2`.
- 다른 배포판(Humble 등)과 같은 PC에서 통신할 때는 양쪽 모두 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`.

검증 환경: Ubuntu 22.04.5 호스트, Docker 28.1, NVIDIA Container Toolkit 1.19.0 / Ubuntu 24.04 호스트, Docker 29.10, Toolkit 1.20.2.
