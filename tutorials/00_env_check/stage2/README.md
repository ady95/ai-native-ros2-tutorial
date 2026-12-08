# 00-2. Nav2 · MoveIt 2 기준 시나리오

설치한 Nav2와 MoveIt 2가 화면 없이(Headless) 끝까지 동작하는지 확인합니다.

## Nav2 (TurtleBot3 sandbox)

```bash
./run_nav2.sh amcl   # 기존 지도 + AMCL 위치 추정
./run_nav2.sh slam   # slam_toolbox로 지도를 만들며 주행, results/slam_map.* 저장
```

출발점에서 목표 4곳을 차례로 주행하고 `results/nav2_<모드>.json`에 결과를 남깁니다.
정상이라면 `"success": 4, "total": 4`입니다.

> SLAM 모드의 `map` 원점은 로봇 출발 위치입니다. 스크립트가 목표 좌표를 자동으로 옮깁니다.
> 목표가 아직 만들어지지 않은 지도 밖에 있으면 지도 경계까지 먼저 간 뒤 목표로 갑니다(`via_map_edge`).

## MoveIt 2 (Panda, mock 하드웨어)

Panda 설정 패키지가 필요합니다.

```bash
sudo apt install -y ros-jazzy-moveit-resources-panda-moveit-config
./run_moveit.sh
```

apt를 쓸 수 없으면 소스로 빌드하고 `EXT_WS`로 지정합니다.

```bash
mkdir -p ~/ext_ws/src && cd ~/ext_ws/src
git clone --depth 1 -b 3.1.0 https://github.com/moveit/moveit_resources.git
cd ~/ext_ws && colcon build --packages-select moveit_resources_panda_description moveit_resources_panda_moveit_config
EXT_WS=~/ext_ws ./run_moveit.sh
```

관절 목표 3개, 자세 목표 3개, 벽을 세운 뒤 우회하는 자세 목표 1개를 계획·실행합니다.
정상이라면 `"success": 7, "total": 7`이고, 벽이 있을 때 궤적 시간이 더 깁니다.
계획이 실패하면 최대 3번까지 다시 요청하고, 단계별 시도 횟수를 `attempts`에 남깁니다.
같은 스크립트를 Gazebo의 UR에 쓰려면 `--robot ur`을 줍니다(`../../01_common_robots/ur` 참고).

## 정리

두 스크립트 모두 `setsid`로 띄운 launch를 프로세스 그룹 단위로 종료합니다.
남은 프로세스가 있으면 다음 실행의 `/clock`이 섞여 결과가 틀어지므로, 직접 실행했다면 아래로 확인하세요.

```bash
pgrep -af "[c]omponent_container|[g]z sim|[p]arameter_bridge|[m]ove_group"
```

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Nav2 1.3.14, slam_toolbox 2.8.5, MoveIt 2.12.4, moveit_resources 3.1.0.
