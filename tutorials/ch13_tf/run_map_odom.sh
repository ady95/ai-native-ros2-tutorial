#!/usr/bin/env bash
# map·odom·base_footprint 관계 관찰 (13-2)
# TurtleBot3 + Nav2(AMCL, 기존 지도)를 띄우고, 초기 위치를 준 뒤 전진시키며 세 변환을 조회한다.
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-64}"
export GZ_PARTITION="${GZ_PARTITION:-map_odom}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
TB3=../01_common_robots/turtlebot3
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
mkdir -p results

setsid ros2 launch "$TB3/tb3_headless.launch.py" > results/mo_sim.log 2>&1 &
SIM_PG=$!
sleep 8
setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True slam:=False \
  map:="$TB3_NAV/map/map.yaml" params_file:="$TB3_NAV/param/waffle_pi.yaml" \
  > results/mo_nav.log 2>&1 &
NAV_PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$NAV_PG -$SIM_PG 2>/dev/null; sleep 2; done' EXIT
sleep 15

# 로봇이 실제로 놓인 곳(-2.0, -0.5)을 AMCL에 알려 준다
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}" \
  > /dev/null 2>&1
sleep 5

show() {  # 세 변환을 한 번씩 조회
  echo "-- $1"
  for pair in "map odom" "odom base_footprint" "map base_footprint"; do
    set -- $pair
    timeout -s INT 3 ros2 run tf_practice frame_watcher --ros-args -p use_sim_time:=true \
      -p target_frame:=$1 -p source_frame:=$2 2>&1 | grep -m1 -- '->' | sed 's/.*]: //'
  done
}

show "출발 직후"
setsid ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.2}, angular: {z: 0.3}}}" > /dev/null 2>&1 &
PUB_PG=$!
sleep 8
kill -INT -- -$PUB_PG 2>/dev/null
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped "{}" > /dev/null 2>&1
sleep 2
show "8초 주행 뒤"
