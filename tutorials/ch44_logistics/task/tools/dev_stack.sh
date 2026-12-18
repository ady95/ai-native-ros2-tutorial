#!/usr/bin/env bash
# 개발용: Gazebo(turtlebot3_world, 화면 없음) + Nav2를 백그라운드로 띄운다.
# 사용법: tools/dev_stack.sh start | stop | status
#   로그: .dev/sim.log, .dev/nav.log   (같은 작업 공간에서 한 번에 하나만)
cd "$(dirname "$0")/.."
D=.dev; mkdir -p "$D"
source /opt/ros/jazzy/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
TB3_NAV=/opt/ros/jazzy/share/turtlebot3_navigation2
TB3_LAUNCH="$PWD/tools/tb3_headless.launch.py"
case "${1:-status}" in
  start)
    [ -f "$D/pgids" ] && { echo "이미 실행 중입니다. 먼저 stop"; exit 1; }
    sed -e "s#yaml_filename: \"map.yaml\"#yaml_filename: \"$TB3_NAV/map/map.yaml\"#" \
      "$TB3_NAV/param/$TURTLEBOT3_MODEL.yaml" > "$D/nav2_params.yaml"
    setsid ros2 launch "$TB3_LAUNCH" > "$D/sim.log" 2>&1 < /dev/null & echo $! >> "$D/pgids"
    timeout 60 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --field header.frame_id > /dev/null 2>&1
    setsid ros2 launch nav2_bringup bringup_launch.py use_sim_time:=True \
      map:="$TB3_NAV/map/map.yaml" params_file:="$D/nav2_params.yaml" > "$D/nav.log" 2>&1 < /dev/null &
    echo $! >> "$D/pgids"
    echo "started (Nav2는 초기 위치를 받아야 활성화됩니다)";;
  stop)
    [ -f "$D/pgids" ] || { echo "실행 중이 아닙니다"; exit 0; }
    for sig in INT TERM KILL; do
      while read -r pg; do kill -"$sig" -- -"$pg" 2>/dev/null; done < "$D/pgids"; sleep 3
    done
    rm -f "$D/pgids"; echo stopped;;
  status)
    [ -f "$D/pgids" ] && echo running || echo stopped;;
esac
