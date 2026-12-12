#!/usr/bin/env bash
# 빈 월드에 상자를 놓고 obstacle_distance 노드의 거리와 구역 판정을 검증한다(22-3).
# 결과: results/obstacle<RUN>.json
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-22}" GZ_PARTITION="${GZ_PARTITION:-ch22_$$}" GZ_IP=127.0.0.1
TAG="${RUN:+_$RUN}"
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

# 상자가 든 월드(lidar_fusion/worlds/box_world.sdf)에 로봇을 원점에 놓는다. EKF는 쓰지 않는다
WORLD="$(ros2 pkg prefix lidar_fusion)/share/lidar_fusion/worlds/box_world.sdf"
setsid ros2 launch lidar_fusion tb3_fusion.launch.py world_file:="$WORLD" ekf:=false ekf_tf:=false \
  > "results/obstacle_sim$TAG.log" 2>&1 &
PGS+=($!)
sleep 8
setsid ros2 run ros_gz_bridge parameter_bridge \
  '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
  --ros-args -r /world/default/dynamic_pose/info:=/ground_truth > /dev/null 2>&1 &
PGS+=($!)
setsid ros2 run lidar_fusion obstacle_distance --ros-args -p use_sim_time:=true \
  -p warn_distance:=0.5 -p stop_distance:=0.3 > "results/obstacle_node$TAG.log" 2>&1 &
PGS+=($!)

timeout 180 python3 obstacle_check.py --ros-args -p use_sim_time:=true \
  > "results/obstacle$TAG.json" 2> "results/obstacle$TAG.err"
echo "obstacle_check: exit=$?"
cat "results/obstacle$TAG.json"
