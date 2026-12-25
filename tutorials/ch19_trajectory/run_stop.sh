#!/usr/bin/env bash
# 19장: 빠른 궤적을 도중에 멈추고 정지 과정을 잰다.
# 사용법: ./run_stop.sh [최대 감속도 rad/s^2, 기본 0=끔] [Gazebo 위치 이득, 기본 0.1] [반복, 기본 5]
# 결과: results/stop_d<감속도>_g<이득>/
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
[ -n "$SKIP_BUILD" ] || colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
export GZ_PARTITION="${GZ_PARTITION:-ch19_stop}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
DECEL="${1:-0}"; GAIN="${2:-0.1}"; N="${3:-5}"
OUT="$PWD/results/stop_d${DECEL}_g${GAIN}"
mkdir -p "$OUT"
python3 make_controllers.py "$DECEL" "$GAIN" > "$OUT/controllers.yaml" || exit 1

setsid ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e \
  gazebo_gui:=false launch_rviz:=false initial_joint_controller:=joint_trajectory_controller \
  controllers_file:="$OUT/controllers.yaml" > "$OUT/sim.log" 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
for i in $(seq 1 90); do
  ros2 control list_controllers 2>/dev/null | grep -q "^joint_trajectory_controller.*active" && break
  sleep 1
done
for trigger in ${TRIGGERS:-cancel tolerance}; do
  ros2 run trajectory_basics stop_test --ros-args -p use_sim_time:=true \
    -p trigger:=$trigger -p trials:=$N -p trace_dir:="$OUT" | tee "$OUT/$trigger.jsonl"
done
grep -iE "position_proportional_gain|hold position on cancel" "$OUT/sim.log"
