#!/usr/bin/env bash
# 19장: UR5e(Gazebo, Headless, MoveIt 없음)를 띄우고 관절 궤적 액션을 여러 조건으로 보낸다.
# 사용법: ./run_trajectory.sh [반복 횟수, 기본 3]      결과: results/
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export GZ_PARTITION="${GZ_PARTITION:-ch19_traj}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p results

setsid ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e \
  gazebo_gui:=false launch_rviz:=false initial_joint_controller:=joint_trajectory_controller \
  > results/sim.log 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
for i in $(seq 1 90); do
  ros2 control list_controllers 2>/dev/null | grep -q "^joint_trajectory_controller.*active" && break
  sleep 1
done
ros2 control list_controllers

send() {  # $1 = 결과 파일 이름, 나머지 = 파라미터
  local name=$1; shift
  ros2 run trajectory_basics send_trajectory --ros-args -p use_sim_time:=true "$@" \
    > "results/$name.json"
  echo "== $name"; cat "results/$name.json"
}
for i in $(seq 1 "${1:-3}"); do send "normal_$i"; done
send wrong_joint -p mode:=wrong_joint
send partial -p mode:=partial
send fast -p scale:=0.3
send fast_tight -p scale:=0.3 -p path_tolerance:=0.02
