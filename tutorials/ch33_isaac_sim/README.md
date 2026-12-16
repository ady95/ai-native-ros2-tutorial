# 33. Isaac Sim ROS 2 Bridge 연동

Isaac Sim 6.2 컨테이너를 Headless로 띄우고 UR5e와 카메라를 올립니다. ROS 2 Bridge로 `/clock`,
`/joint_states`, `/rgb`, `/camera_info`를 내보내고 `/joint_command`로 팔을 움직입니다.
같은 점검을 Gazebo(19장 UR5e)에도 돌려 결과와 비용을 비교합니다.

요구 사항: Linux, NVIDIA RTX GPU(호환성 검사 최소 VRAM 10 GB), 드라이버 595 이상 권장,
Docker + NVIDIA Container Toolkit, 디스크 여유 30 GB 이상(이미지 20.7 GB + 캐시).
ROS 2 쪽은 호스트의 Jazzy 또는 `ros:jazzy` 컨테이너.

| 파일 | 내용 |
|---|---|
| `run_isaac.sh` | Isaac Sim 컨테이너 실행. 캐시 폴더 연결, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (33-2) |
| `ur5e_bridge.py` | Isaac Sim 안에서 도는 장면·그래프 스크립트. `--realtime`, `--no-camera` (33-2) |
| `isaac_check.py` | ROS 2 쪽 점검: 토픽 주기·RTF·시간 동기화, 보간 위치 명령 추종 오차 (33-2, 33-3) |
| `run_gazebo.sh` | 비교용 Gazebo UR5e를 위치 제어기로 띄우고 같은 점검 (33-3) |

## 실행

```bash
docker pull nvcr.io/nvidia/isaac-sim:6.2.0
cd ~/work/ai-native-ros2-tutorial/tutorials/ch33_isaac_sim
./run_isaac.sh --realtime --duration 300         # 터미널 1. "재생 시작"이 보일 때까지 기다림
```

```bash
# 터미널 2 (호스트 Jazzy). 컨테이너와 주고받으려면 이 설정이 꼭 필요하다
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 topic list
python3 isaac_check.py
```

처음 실행할 때는 셰이더를 컴파일하느라 재생 시작 뒤에도 3분가량 시뮬레이션 루프가 멈춥니다(토픽도 멈춤).
캐시(`~/docker/isaac-sim/cache/kit`)가 남으므로 두 번째부터는 바로 돌아갑니다.

## Gazebo 비교 (33-3)

```bash
sudo apt install ros-jazzy-ur-simulation-gz ros-jazzy-position-controllers ros-jazzy-ros2controlcli
./run_gazebo.sh
```

검증 환경: Ubuntu 22.04 호스트, RTX 3090 24 GB, 드라이버 595.112, Docker 28.1,
Isaac Sim 6.2.0 컨테이너(번들 Jazzy), ros:jazzy, ur_simulation_gz 2.6.0, Gazebo Sim 8.
