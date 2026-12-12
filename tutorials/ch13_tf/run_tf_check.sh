#!/usr/bin/env bash
# TurtleBot3(Headless Gazebo)를 띄우고 TF를 여러 방법으로 조회한다. 결과: results/
# 사용법: ./run_tf_check.sh
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-62}"
export GZ_PARTITION="${GZ_PARTITION:-tf_check}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
TB3=../01_common_robots/turtlebot3
mkdir -p results

setsid ros2 launch "$TB3/tb3_headless.launch.py" > results/sim.log 2>&1 &
SIM_PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$SIM_PG 2>/dev/null; sleep 2; done' EXIT
sleep 15

echo "== tf2_echo odom base_scan"
timeout 4 ros2 run tf2_ros tf2_echo odom base_scan 2>&1 | head -8

echo "== view_frames"
(cd results && ros2 run tf2_tools view_frames > /dev/null 2>&1; ls frames_*)

echo "== /imu frame_id"
timeout 10 ros2 topic echo /imu sensor_msgs/msg/Imu --field header.frame_id --once 2>/dev/null

watch() {  # $1 = query 방식
  echo "== frame_watcher query=$1"
  timeout -s INT 5 ros2 run tf_practice frame_watcher --ros-args -p use_sim_time:=true \
    -p target_frame:=odom -p source_frame:=base_scan -p query:="$1" 2>&1 | grep frame_watcher
}

# 0.2 m/s로 전진시키며 조회 (TurtleBot3의 cmd_vel은 TwistStamped)
setsid ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.2}}}" > /dev/null 2>&1 &
PUB_PG=$!
watch latest
kill -INT -- -$PUB_PG 2>/dev/null
# Gazebo DiffDrive 플러그인은 마지막 명령을 계속 따르므로 정지 명령을 따로 보낸다
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{}" > /dev/null 2>&1
watch now
watch now_wait
