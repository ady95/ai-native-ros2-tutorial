---
name: ros2-nav2-integration
description: 이동 로봇(TurtleBot3 등)에 Nav2를 붙이고 Python으로 목표 주행을 제어하는 방법(nav2_bringup, AMCL/SLAM, nav2_simple_commander BasicNavigator). Nav2 launch 구성, 초기 위치, 순찰·경유지 주행 노드를 만들 때 사용한다.
---

# Nav2 통합 (Jazzy, Nav2 1.3)

## 1. Nav2 띄우기

```python
IncludeLaunchDescription(PythonLaunchDescriptionSource(
    os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
    launch_arguments={'use_sim_time': 'True', 'map': <map.yaml>, 'params_file': <params.yaml>,
                      'slam': 'False'}.items())
```

- TurtleBot3: 지도 `turtlebot3_navigation2/map/map.yaml`, 파라미터 `turtlebot3_navigation2/param/<모델>.yaml`
- `nav2_bringup/tb3_simulation_launch.py`·`turtlebot3_navigation2/navigation2.launch.py`는 RViz를 띄우거나
  `use_sim_time` 기본값이 false라 Headless 시뮬레이션에는 `bringup_launch.py`를 직접 쓴다
- 시뮬레이터가 먼저 뜨도록 Nav2를 `TimerAction(period=5.0, ...)`으로 조금 늦추면 TF 경고가 줄어든다
- TurtleBot3 Jazzy의 `cmd_vel`은 `geometry_msgs/msg/TwistStamped`다(Twist 아님)

## 2. 초기 위치(AMCL)

- AMCL은 초기 위치를 받기 전까지 `map` TF를 내지 않는다
- `/initialpose`(PoseWithCovarianceStamped, frame `map`)를 보내고 `/amcl_pose`를 받을 때까지 기다린다
- `Failed to transform initial pose in time (extrapolation into the future)` 경고는 시뮬레이션 시간에서 흔하고,
  뒤에 `Setting pose`가 찍히면 위치는 설정된 것이다
- **초기 위치를 너무 자주 다시 보내지 않는다.** 받을 때마다 AMCL이 필터를 초기화해 `/amcl_pose`를 끝내 못 낸다(재전송 간격 2초 이상)

## 3. nav2_simple_commander.BasicNavigator 주의점

```python
nav = BasicNavigator(node_name='my_node')      # 노드 이름을 파라미터 YAML 키와 맞춘다
nav.setInitialPose(pose); nav.waitUntilNav2Active(localizer='amcl')
nav.goToPose(goal)
while not nav.isTaskComplete(): feedback = nav.getFeedback()
result = nav.getResult()                         # TaskResult.SUCCEEDED / FAILED / CANCELED
```

- **use_sim_time=True에서 `waitUntilNav2Active(localizer='amcl')`가 끝나지 않을 수 있다.** 내부 초기 위치 대기 루프가
  `spin_once(timeout_sec=1.0)`마다 초기 위치를 다시 보내는데, `/clock` 때문에 수 ms마다 재전송되어 AMCL이 계속 초기화된다.
  → `_waitForNodeToActivate('amcl')` 후 초기 위치를 한 번 보내고, `initial_pose_received`가 참이 될 때까지
  `time.monotonic()`으로 2초마다만 재전송하는 루프를 직접 쓰고, 이어서 `_waitForNodeToActivate('bt_navigator')`
- **상속할 때 이름 충돌**: BasicNavigator는 `self.status`, `self.feedback`, `self.result_future`, `self.goal_handle`,
  `self.initial_pose` 등을 속성으로 쓴다. 같은 이름의 메서드를 만들면 덮어써져 `'NoneType' object is not callable`
- BasicNavigator의 대기 함수들은 자기 노드만 spin한다. 그동안 센서 콜백을 꾸준히 처리해야 하면
  센서 처리용 노드를 따로 만들어 별도 executor·스레드에서 spin한다
- launch의 `Node(name=...)`은 그 프로세스의 **모든** 노드 이름을 바꾼다. 한 프로세스에 노드가 여럿이면 `name=`을 주지 말고 코드에서 이름을 정한다

## 4. 센서 처리 (LaserScan)

- TurtleBot3 LDS는 `angle_min=0`, 0~2π로 나온다. 정면 ±θ를 고를 때 각도를 (-π, π]로 정규화해야 정면 왼쪽·오른쪽이 모두 들어간다
  (`math.atan2(math.sin(a), math.cos(a))`)
- 유효 값: 유한하고 `range_min ≤ r ≤ range_max`
- 구독 QoS는 `qos_profile_sensor_data`

## 5. 결과 확인

- 도착 판정은 `getResult()`, 최종 위치 오차는 TF `map`→`base_footprint`로 잰다(xy 허용 오차 기본 0.25 m)
- SLAM 모드에서는 지도 원점이 출발 위치이고, 아직 지도 밖인 목표는 플래너가 `Goal Coordinates ... was outside bounds`로 즉시 거부한다
