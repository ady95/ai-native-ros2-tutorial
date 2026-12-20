#!/usr/bin/env bash
# 46장 작업장 시뮬레이션: 팔 쪽(도메인 46)을 먼저 띄우고, 월드가 뜨면 이동 로봇 쪽(도메인 47)을 넣는다.
# 사용법: ./sim.sh start | stop | status       로그: results/arm.log, results/mobile.log
cd "$(dirname "$0")" || exit 1
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION="${GZ_PARTITION:-ch46}" GZ_IP="${GZ_IP:-127.0.0.1}" TURTLEBOT3_MODEL=waffle_pi
ARM_DOMAIN=${ARM_DOMAIN:-46}
MOBILE_DOMAIN=${MOBILE_DOMAIN:-47}
mkdir -p results
case "$1" in
  start)
    [ -f map/cell46.pgm ] && [ -f map/keepout46.pgm ] || python3 make_map.py
    ROS_DOMAIN_ID=$ARM_DOMAIN setsid ros2 launch ./arm46.launch.py > results/arm.log 2>&1 &
    echo $! > results/arm.pgid
    # 월드가 떠야 로봇을 넣을 수 있다
    for _ in $(seq 60); do
      gz service -l 2>/dev/null | grep -q '/world/cell46/create' && break
      sleep 2
    done
    ROS_DOMAIN_ID=$MOBILE_DOMAIN setsid ros2 launch ./mobile46.launch.py > results/mobile.log 2>&1 &
    echo $! > results/mobile.pgid
    echo "started" ;;
  stop)
    for f in results/mobile.pgid results/arm.pgid; do
      PG=$(cat "$f" 2>/dev/null)
      [ -n "$PG" ] && for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
      rm -f "$f"
    done
    echo stopped ;;
  status)
    for f in results/arm.pgid results/mobile.pgid; do
      PG=$(cat "$f" 2>/dev/null)
      echo "$f: $([ -n "$PG" ] && ps -o pid= -g "$PG" | wc -l || echo 0) processes"
    done ;;
  *) echo "usage: $0 start|stop|status"; exit 1 ;;
esac
