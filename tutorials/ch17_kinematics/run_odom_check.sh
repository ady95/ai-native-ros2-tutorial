#!/usr/bin/env bash
# 04장 점검용 로봇(env_check_bot)을 Headless로 띄우고, 호를 그리며 오도메트리를 직접 계산해 비교한다.
# 사용법: ./run_odom_check.sh [v] [w] [시간]      결과: results/odom_check.json
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src ../00_env_check/src > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}"
export GZ_PARTITION="${GZ_PARTITION:-ch17_odom}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p results

setsid ros2 launch env_check_bot sim.launch.py headless:=true > results/sim.log 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
timeout 120 ros2 run kinematics_basics odom_check --ros-args -p use_sim_time:=true \
  -p v:="${1:-0.2}" -p w:="${2:-0.4}" -p duration:="${3:-6.0}" | tee results/odom_check.json
echo "== Gazebo가 아는 실제 위치(참값)"
gz model -m env_check_bot -p 2>/dev/null | sed -n '/Pose/,$p'
