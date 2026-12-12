#!/usr/bin/env bash
# 20장: 노이즈 센서 월드를 띄우고 QoS를 확인한 뒤, 명세 두 개(보통·엄격)로 자동 점검한다.
# 이어서 같은 점검기를 04장 점검용 로봇(env_check_bot)에 명세만 바꿔 적용한다.
# 사용법: ./run_sensor_check.sh        결과: results/
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src ../00_env_check/src > /dev/null || exit 1
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export GZ_PARTITION="${GZ_PARTITION:-ch20_sensors}"
export GZ_IP="${GZ_IP:-127.0.0.1}"
CFG=install/sensor_check/share/sensor_check/config
mkdir -p results

check() {  # $1 = 결과 이름, $2 = 명세 파일
  ros2 run sensor_check checker --ros-args -p use_sim_time:=true -p spec:="$2" > "results/$1.json"
  local rc=$?
  sed -i '/^\[ros2run\]/d' "results/$1.json"     # ros2 run이 덧붙이는 종료 안내 줄 제거
  echo "== $1: exit=$rc"
}
stop() { for s in INT TERM KILL; do kill -$s -- -"$1" 2>/dev/null; sleep 2; done; }

setsid ros2 launch sensor_check noisy_sensors.launch.py > results/sim.log 2>&1 &
PG=$!
trap 'stop $PG' EXIT
sleep 8

echo "== QoS: /scan(SENSOR_DATA)과 /imu(기본)"
ros2 topic info -v /scan | grep -E "Node name|Endpoint type|Reliability|Durability" | head -4
ros2 topic info -v /imu | grep -E "Reliability" | head -1
echo "== RELIABLE로 /scan 구독 시도"
timeout 6 ros2 topic echo --qos-reliability reliable /scan sensor_msgs/msg/LaserScan \
  --field header.stamp 2>&1 | head -2
echo "== lazy 브리지: Gazebo 쪽 /camera/image 구독자 (ROS 구독자 없음 → 있음)"
gz topic -i -t /camera/image | grep -iA1 "subscribers"
timeout 6 ros2 topic hz /camera/image_raw > /dev/null 2>&1 &
HZ=$!
sleep 4; gz topic -i -t /camera/image | grep -iA1 "subscribers"; wait $HZ

check check_normal "$CFG/noisy_sensors.yaml"
check check_strict "$CFG/noisy_sensors_strict.yaml"
stop $PG

setsid ros2 launch env_check_bot sim.launch.py headless:=true > results/sim_bot.log 2>&1 &
PG=$!
sleep 12
check check_env_check_bot "$CFG/env_check_bot.yaml"
