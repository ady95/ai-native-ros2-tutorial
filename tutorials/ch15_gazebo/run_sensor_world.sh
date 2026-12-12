#!/usr/bin/env bash
# sensor_world를 Headless로 띄우고 점검한다. 결과: results/
# 사용법: ./run_sensor_world.sh
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-67}"
export GZ_PARTITION="${GZ_PARTITION:-sensor_world}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p results

setsid ros2 launch ./sensor_world.launch.py > results/sim.log 2>&1 &
SIM_PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$SIM_PG 2>/dev/null; sleep 2; done' EXIT

timeout 120 python3 sensor_check.py > results/sensor_sim.json
timeout 120 python3 sensor_check.py --wall > results/sensor_wall.json
cat results/sensor_sim.json results/sensor_wall.json

# Gazebo 쪽에서 직접 본 실시간 비율(RTF)
timeout 5 gz topic -e -t /world/sensor_world/stats -n 1 | grep -E "real_time_factor|sim_time|iterations" -A2 | head -12
