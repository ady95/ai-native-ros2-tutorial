#!/usr/bin/env bash
# Isaac ROS apriltag 예제 데이터(rosbag)를 NGC에서 받는다 (32-2). 로그인 불필요.
# Isaac ROS 4.x 대상이므로 4.x 중 가장 높은 버전을 고른다 (2026-12 기준 4.0.0).
set -euo pipefail
: "${ISAAC_ROS_WS:?ISAAC_ROS_WS를 지정하세요}"
NAME=isaac_ros_apriltag_assets
API=https://api.ngc.nvidia.com/v2/resources/nvidia/isaac/$NAME/versions
VER=$(curl -fsSL "$API" | jq -r '.recipeVersions[].versionId' | grep '^4\.' | sort -V | tail -1)
echo "에셋 버전: $VER"
mkdir -p "$ISAAC_ROS_WS/isaac_ros_assets"
cd "$ISAAC_ROS_WS/isaac_ros_assets"
curl -fL --progress-bar -o quickstart.tar.gz "$API/$VER/files/quickstart.tar.gz"
tar xzf quickstart.tar.gz && rm quickstart.tar.gz
ls isaac_ros_apriltag
