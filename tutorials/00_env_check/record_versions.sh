#!/usr/bin/env bash
# 설치 버전 기록: 이 책의 실습에 쓰는 주요 패키지 버전을 results/versions.txt에 남긴다.
# 사용법: ./record_versions.sh
# 결과가 책과 다를 때 가장 먼저 비교할 자료이므로, 설치·업그레이드 후마다 실행해 둔다.
cd "$(dirname "$0")"
mkdir -p results
OUT=results/versions.txt
PKGS=(
  ros-jazzy-desktop ros-dev-tools
  ros-jazzy-ros-gz ros-jazzy-gz-sim-vendor
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control ros-jazzy-xacro
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-robot-localization
  ros-jazzy-moveit
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations
  ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-ur-moveit-config
  ros-jazzy-foxglove-bridge ros-jazzy-rosbag2-storage-mcap
)
{
  echo "# 기록 시각: $(date '+%Y-%m-%d %H:%M')"
  echo "os: $(lsb_release -ds)"
  echo "kernel: $(uname -r)"
  if command -v nvidia-smi > /dev/null; then
    echo "gpu: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader)"
  else
    echo "gpu: (nvidia-smi 없음)"
  fi
  source /opt/ros/jazzy/setup.bash
  echo "gazebo: $(gz sim --version 2>/dev/null | head -1)"
  echo "ros-jazzy 패키지 수: $(dpkg -l | grep -c '^ii  ros-jazzy-')"
  echo
  for p in "${PKGS[@]}"; do
    v=$(dpkg-query -W -f='${Version}' "$p" 2>/dev/null)
    printf '%-36s %s\n' "$p" "${v:-(설치 안 됨)}"
  done
} > "$OUT"
cat "$OUT"
