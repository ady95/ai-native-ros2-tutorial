#!/usr/bin/env bash
# UR5e 모델(robot_state_publisher)만 띄우고, DH 정기구학과 TF를 비교한다. 시뮬레이터 없음.
# 사용법: ./run_fk_vs_tf.sh
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}"

setsid ros2 launch kinematics_basics ur_model.launch.py > /tmp/ur_model_$$.log 2>&1 &
PG=$!
trap 'kill -INT -- -$PG 2>/dev/null; sleep 2; kill -KILL -- -$PG 2>/dev/null; rm -f /tmp/ur_model_$$.log' EXIT
sleep 3
ros2 run kinematics_basics fk_vs_tf
