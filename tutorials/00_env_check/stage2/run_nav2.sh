#!/usr/bin/env bash
# Nav2 기준 시나리오 (Headless). 사용법: ./run_nav2.sh [amcl|slam]
cd "$(dirname "$0")"
MODE="${1:-amcl}"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-78}" GZ_PARTITION="${GZ_PARTITION:-nav2_check}" GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p results

SLAM_ARG=False; [ "$MODE" = slam ] && SLAM_ARG=True
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=False slam:=$SLAM_ARG \
  > "results/nav2_${MODE}_launch.log" 2>&1 &
LAUNCH_PID=$!

if [ "$MODE" = slam ]; then
  timeout 900 python3 nav2_check.py --slam > "results/nav2_${MODE}.json" 2> "results/nav2_${MODE}.err"
  ros2 run nav2_map_server map_saver_cli -f "results/slam_map" > /dev/null 2>&1
else
  timeout 900 python3 nav2_check.py > "results/nav2_${MODE}.json" 2> "results/nav2_${MODE}.err"
fi
echo "exit=$?"

kill -INT "$LAUNCH_PID" 2>/dev/null; sleep 8
pkill -f "gz sim" 2>/dev/null; wait 2>/dev/null
cat "results/nav2_${MODE}.json"
