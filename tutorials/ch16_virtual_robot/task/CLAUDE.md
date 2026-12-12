# 작업 공간 규칙

- ROS 2 Jazzy: 명령 전에 `source /opt/ros/jazzy/setup.bash`. 셸 스크립트에서 `set -u`를 쓰지 않는다(setup.bash가 실패한다).
- 시뮬레이션은 화면 없이 실행한다. GUI를 띄우지 않는다.
- `ROS_DOMAIN_ID`, `GZ_PARTITION`, `GZ_IP`는 이미 정해져 있다. 바꾸지 않는다.
- 백그라운드로 띄운 프로세스는 `setsid`로 띄우고 프로세스 그룹 ID로 종료한다. `pkill -f`·`killall`은 쓰지 않는다.
- 측정은 시뮬레이션 시간 기준으로 한다. 확인용 노드도 `use_sim_time:=true`로 실행한다.
- Jazzy의 diff_drive_controller와 TurtleBot3 계열 브리지는 `TwistStamped`를 쓴다.
