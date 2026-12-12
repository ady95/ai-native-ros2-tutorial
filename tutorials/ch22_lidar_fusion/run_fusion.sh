#!/usr/bin/env bash
# robot_localization EKF를 붙인 TurtleBot3로 주행 패턴을 돌며 /odom·/odometry/filtered를 참값과 비교한다(22-2).
# 21장 odom_lab이 먼저 빌드되어 있어야 한다(../ch21_odometry/install).
# 사용법: ./run_fusion.sh [패턴, 기본 square] [반복, 기본 3] [ekf_tf, 기본 true]
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source ../ch21_odometry/install/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-22}" GZ_PARTITION="${GZ_PARTITION:-ch22_$$}" GZ_IP=127.0.0.1
PATTERN="${1:-square}"; REPEAT="${2:-3}"; EKF_TF="${3:-true}"
TAG="fusion_${PATTERN}_${REPEAT}_tf${EKF_TF}${RUN:+_$RUN}"
mkdir -p results
PGS=()   # 이 스크립트가 띄운 프로세스 그룹. 중간에 끊겨도(Ctrl+C, 파이프 종료) 반드시 정리한다
cleanup() {
  for sig in INT TERM KILL; do
    for pg in "${PGS[@]}"; do kill -"$sig" -- -"$pg" 2>/dev/null; done
    sleep 2
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP PIPE
# 같은 도메인에 이전 실행의 노드가 남아 있으면 토픽이 섞인다(24-4)
if [ -n "$(ros2 node list --no-daemon 2>/dev/null)" ]; then
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID 에 실행 중인 노드가 있습니다. 먼저 정리하세요." >&2; exit 1
fi

setsid ros2 launch lidar_fusion tb3_fusion.launch.py ekf_tf:="$EKF_TF" > "results/${TAG}_sim.log" 2>&1 &
PGS+=($!)
setsid ros2 run ros_gz_bridge parameter_bridge \
  '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
  --ros-args -r /world/default/dynamic_pose/info:=/ground_truth > /dev/null 2>&1 &
PGS+=($!)
sleep 10
# odom → base_footprint를 누가 발행하는지 기록한다(13-2: 발행자는 하나여야 한다)
timeout 10 ros2 run tf2_ros tf2_echo odom base_footprint --ros-args -p use_sim_time:=true \
  > "results/${TAG}_tf.txt" 2>&1
ros2 topic info /tf -v > "results/${TAG}_tf_publishers.txt" 2>&1

timeout 400 ros2 run odom_lab odom_accuracy --ros-args -p use_sim_time:=true \
  -p pattern:="$PATTERN" -p repeat:="$REPEAT" > "results/${TAG}.json" 2> "results/${TAG}.err"
echo "$TAG: exit=$?"
cat "results/${TAG}.json"
