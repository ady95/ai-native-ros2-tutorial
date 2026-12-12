#!/usr/bin/env bash
# 18-3: 04장 점검용 로봇으로 제어기 명령을 다루고 차동 구동 제어기의 계단 응답을 잰다.
# 사용법: ./run_step_response.sh        결과: results/
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src ../00_env_check/src > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-72}"
export GZ_PARTITION="${GZ_PARTITION:-ch18_step}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p results

setsid ros2 launch env_check_bot sim.launch.py headless:=true > results/sim.log 2>&1 &
PG=$!
trap 'for s in INT TERM KILL; do kill -$s -- -$PG 2>/dev/null; sleep 2; done' EXIT
for i in $(seq 1 60); do   # 제어기가 active가 될 때까지 기다린다
  ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break
  sleep 1
done

echo "== list_controllers"; ros2 control list_controllers
echo "== list_hardware_interfaces"; ros2 control list_hardware_interfaces

echo "== 계단 응답 1: 제어기 active"
ros2 run control_basics step_response --ros-args -p use_sim_time:=true | tee results/step_active.json

echo "== 제어기 비활성화 후 같은 명령"
ros2 control set_controller_state diff_drive_controller inactive
ros2 run control_basics step_response --ros-args -p use_sim_time:=true -p hold:=2.0 \
  | tee results/step_inactive.json
ros2 control set_controller_state diff_drive_controller active

echo "== Twist(Stamped 아님)로 잘못 보내기"
timeout 8 ros2 topic pub -r 10 /diff_drive_controller/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}}" > /dev/null 2>&1 &
PUB=$!
sleep 4
ros2 topic info /diff_drive_controller/cmd_vel
ros2 topic echo --once /diff_drive_controller/odom nav_msgs/msg/Odometry --field twist.twist.linear
wait $PUB
