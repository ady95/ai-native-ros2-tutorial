#!/usr/bin/env bash
# TurtleBot3(Gazebo, Headless) + Nav2로 목표 4곳을 주행한다.
# 사용법: ./run_tb3_nav2.sh [amcl|slam]   결과: results/tb3_nav2_<모드>.json
#
# 공식 turtlebot3_navigation2/navigation2.launch.py는 RViz를 항상 띄우고 use_sim_time 기본값이 false라
# Headless 시뮬레이션에서는 nav2_bringup/bringup_launch.py를 TurtleBot3 파라미터·지도로 직접 부른다.
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-waffle_pi}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-81}"
export GZ_PARTITION="${GZ_PARTITION:-tb3_nav2}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
MODE="${1:-amcl}"
TAG="${MODE}${RUN:+_$RUN}"   # RUN=2 처럼 주면 결과 파일을 회차별로 남긴다
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
SLAM=False; [ "$MODE" = slam ] && SLAM=True

mkdir -p results
setsid ros2 launch ./tb3_headless.launch.py > "results/tb3_nav2_${TAG}_sim.log" 2>&1 &
SIM_PG=$!
sleep 8
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True slam:="$SLAM" \
  map:="$TB3_NAV/map/map.yaml" params_file:="$TB3_NAV/param/${TURTLEBOT3_MODEL}.yaml" \
  > "results/tb3_nav2_${TAG}_nav.log" 2>&1 &
NAV_PG=$!

ARGS=(); [ "$MODE" = slam ] && ARGS=(--slam)
timeout 900 python3 ../../00_env_check/stage2/nav2_check.py "${ARGS[@]}" \
  > "results/tb3_nav2_${TAG}.json" 2> "results/tb3_nav2_${TAG}.err"
echo "nav2 $MODE: exit=$?"
if [ "$MODE" = slam ]; then
  timeout 30 ros2 run nav2_map_server map_saver_cli -f results/tb3_slam_map${RUN:+_$RUN} \
    --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 > /dev/null 2>&1
fi

for sig in INT TERM KILL; do kill -"$sig" -- -"$NAV_PG" -"$SIM_PG" 2>/dev/null; sleep 3; done
