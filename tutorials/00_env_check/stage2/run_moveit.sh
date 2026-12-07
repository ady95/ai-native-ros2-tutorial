#!/usr/bin/env bash
# MoveIt 2 기준 시나리오 (Panda, mock 하드웨어, RViz 없음).
# 필요: moveit_resources_panda_moveit_config (apt: ros-jazzy-moveit-resources-panda-moveit-config,
#       또는 moveit_resources 3.1.0 소스 빌드 후 EXT_WS로 지정)
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
[ -n "$EXT_WS" ] && source "$EXT_WS/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-79}"
mkdir -p results

# 공식 demo.launch.py는 RViz를 항상 띄우므로 RViz를 뺀 launch 파일을 사용
setsid ros2 launch ./panda_headless.launch.py > results/moveit_launch.log 2>&1 &
LAUNCH_PID=$!

timeout 600 python3 moveit_check.py > results/moveit.json 2> results/moveit.err
echo "exit=$?"

kill -INT -- -"$LAUNCH_PID" 2>/dev/null; sleep 5
kill -TERM -- -"$LAUNCH_PID" 2>/dev/null; sleep 2
kill -KILL -- -"$LAUNCH_PID" 2>/dev/null
cat results/moveit.json
