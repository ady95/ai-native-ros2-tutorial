#!/usr/bin/env bash
# 공통 로봇 두 대(TurtleBot3 waffle_pi, UR5e)를 URDF로 펼쳐 구조를 점검한다.
# 결과: results/<로봇>.urdf, results/<로봇>.txt(check_urdf + 요약), results/<로봇>.pdf(트리 그림)
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
mkdir -p results

TB3_URDF="$(ros2 pkg prefix turtlebot3_description)/share/turtlebot3_description/urdf/turtlebot3_waffle_pi.urdf"
UR_XACRO="$(ros2 pkg prefix ur_description)/share/ur_description/urdf/ur.urdf.xacro"

xacro "$TB3_URDF" > results/tb3_waffle_pi.urdf || exit 1
xacro "$UR_XACRO" ur_type:=ur5e name:=ur > results/ur5e.urdf || exit 1

for robot in tb3_waffle_pi ur5e; do
  {
    check_urdf "results/$robot.urdf"
    echo
    python3 urdf_summary.py "results/$robot.urdf"
  } > "results/$robot.txt" 2>&1
  (cd results && urdf_to_graphviz "$robot.urdf" "$robot" > /dev/null)
  echo "$robot: $(grep -m1 '^링크' "results/$robot.txt")"
done
