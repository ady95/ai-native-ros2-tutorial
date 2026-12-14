#!/usr/bin/env bash
# 같은 영상으로 GPU(Isaac ROS cuAprilTag)와 CPU(apriltag_ros) 검출을 번갈아 돌려 비교한다 (32-3).
# Isaac ROS 컨테이너 안에서 실행한다. 사용법: ./run_compare.sh [입력Hz ...]   (기본: 15 30 60 120)
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
HERE=$(cd "$(dirname "$0")" && pwd)
A=${ISAAC_ROS_WS:?ISAAC_ROS_WS를 지정하세요}/isaac_ros_assets/isaac_ros_apriltag
DB3=$A/quickstart.bag/quickstart.bag_0.db3
RATES=${*:-15 30 60 120}
DUR=${DUR:-20}
OUT=${OUT:-$HERE/results}; mkdir -p "$OUT"; : > "$OUT/compare.jsonl"

# 이전 실행이 남긴 재생·검출 프로세스가 있으면 입력이 겹쳐 측정이 틀어진다
if pgrep -f "bag play|replay.py|component_container|lib/apriltag_ros/apriltag_node" > /dev/null; then
  echo "이미 실행 중인 재생기 또는 검출 노드가 있습니다. 먼저 종료하세요:"
  pgrep -af "bag play|replay.py|component_container|apriltag_node"
  exit 1
fi

stop() { kill -INT "$@" 2>/dev/null; sleep 2; kill "$@" 2>/dev/null; wait "$@" 2>/dev/null; }

run_case() {  # label hz detector_cmd topic type proc
  local label=$1 hz=$2 cmd=$3 topic=$4 type=$5 proc=$6
  bash -c "exec $cmd" > "$OUT/$label-$hz.log" 2>&1 & local det=$!
  sleep 8
  python3 "$HERE/replay.py" "$DB3" --rate "$hz" > /dev/null 2>&1 & local play=$!
  python3 "$HERE/tag_bench.py" --topic "$topic" --type "$type" --proc "$proc" \
    --in-hz "$hz" --duration "$DUR" --label "$label" | tee -a "$OUT/compare.jsonl"
  stop $play; stop $det
  pkill -f component_container 2>/dev/null; pkill -f lib/apriltag_ros/apriltag_node 2>/dev/null; sleep 2
}

GPU_CMD="ros2 launch isaac_ros_examples isaac_ros_examples.launch.py launch_fragments:=apriltag interface_specs_file:=$A/quickstart_interface_specs.json"
cpu_cmd() { echo "ros2 run apriltag_ros apriltag_node --ros-args -p family:=36h11 -p size:=0.162 -p detector.threads:=$1"; }

for hz in $RATES; do
  run_case gpu  "$hz" "$GPU_CMD"     /tag_detections isaac_ros_apriltag_interfaces/msg/AprilTagDetectionArray component_container
  run_case cpu1 "$hz" "$(cpu_cmd 1)" /detections     apriltag_msgs/msg/AprilTagDetectionArray apriltag_node
  run_case cpu4 "$hz" "$(cpu_cmd 4)" /detections     apriltag_msgs/msg/AprilTagDetectionArray apriltag_node
done
echo "결과: $OUT/compare.jsonl"
