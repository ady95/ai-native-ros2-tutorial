#!/usr/bin/env bash
# 45장 시뮬레이션(Gazebo + MoveIt + 흡착 판정)을 백그라운드로 띄우고 내린다.
# 사용법: ./sim.sh start | stop | status     로그: results/sim_<GZ_PARTITION>.log
# 두 벌을 함께 띄우려면 ROS_DOMAIN_ID와 GZ_PARTITION을 다르게 준다(예: ROS_DOMAIN_ID=46 GZ_PARTITION=ch45b).
cd "$(dirname "$0")" || exit 1
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-45}" GZ_PARTITION="${GZ_PARTITION:-ch45}" GZ_IP="${GZ_IP:-127.0.0.1}"
mkdir -p results
PGF=results/sim_$GZ_PARTITION.pgid
case "$1" in
  start)
    setsid ros2 launch ./pp45.launch.py > "results/sim_$GZ_PARTITION.log" 2>&1 &
    echo $! > "$PGF"
    echo "started pgid $(cat "$PGF")" ;;
  stop)
    PG=$(cat "$PGF" 2>/dev/null)
    [ -n "$PG" ] && for sig in INT TERM KILL; do kill -"$sig" -- -"$PG" 2>/dev/null; sleep 3; done
    rm -f "$PGF"; echo stopped ;;
  status)
    PG=$(cat "$PGF" 2>/dev/null)
    [ -n "$PG" ] && ps -o pid= -g "$PG" | wc -l ;;
  *) echo "usage: $0 start|stop|status"; exit 1 ;;
esac
