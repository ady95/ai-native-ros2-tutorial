---
name: ros2-moveit-manipulation
description: UR 로봇팔 + MoveIt 2 + ros2_control + Gazebo Harmonic(Jazzy)로 관절·자세 이동, 궤적 실행, Pick-and-Place를 구현할 때의 함정. move_group·FollowJointTrajectory 요청 코드를 쓰거나, 로봇팔 launch·URDF·그리퍼를 구성하거나, 계획·실행 실패(-4, -10, -2)를 고칠 때 사용한다.
---

# 로봇팔 + MoveIt 2 (UR5e, Jazzy)

## 1. 화면 없는 구성
- `ur_simulation_gz/ur_sim_moveit.launch.py`는 RViz를 강제한다 → `ur_sim_control.launch.py` + move_group을 직접 include
- `ur_sim_control.launch.py`에는 headless 인자가 없다. `world_file` 값 앞에 `-s --headless-rendering `을 붙여 넘긴다(gz_args가 문자열 연결)
- 기본 활성 제어기는 `scaled_joint_trajectory_controller`다. `joint_trajectory_controller`는 비활성이라 그쪽으로 보낸 목표는 실행되지 않는다
  → `timeout 15 ros2 control list_controllers`로 active 제어기를 확인하고 그 이름으로 보낸다
- xacro **주석 안의 `콜론+공백`**도 launch_ros가 YAML로 먼저 파싱해 `Unable to parse the value of parameter robot_description as yaml`로 즉시 실패한다

## 2. 요청 전에 기다릴 것
- move_group 액션 서버는 제어기보다 먼저 뜬다. 바로 요청하면
  - `/joint_states` 미수신 → 관절 0으로 보고 `START_STATE_IN_COLLISION(-10)`
  - 제어기 액션 미연결 → `CONTROL_FAILED(-4)`, 로그 `Action client not connected`
  → 제어기의 follow_joint_trajectory 액션 서버와 `/joint_states` 첫 메시지를 기다린 뒤 요청한다
- 시작 자세는 `wrist_2 = 0`(손목 특이점)이다. 자세 목표 전에 관절 목표로 준비 자세부터 간다

## 3. 요청 메시지
- `request.start_state.is_diff = True`. 비워 두면 요청마다 `Found empty JointState message` ERROR가 찍힌다. `compute_ik`의 `robot_state`도 같다
- `planning_options.replan = True`. 후처리 뒤 충돌로 `INVALID_MOTION_PLAN(-2)` 거부가 가끔 나는데(벽 우회 약 1/8) 재계획으로 해결된다
- 결과의 `planning_time`은 실행 포함 요청에서 항상 0.0이다. 계획 시간은 plan_only 요청으로 따로 잰다
- 방향 경로 제약(orientation constraint)은 OMPL에서 느리고 자주 실패한다(10 s 제한에 4/10). 직선이 필요하면 Pilz `LIN`
- FollowJointTrajectory: 관절 이름이 틀리거나 일부 관절만 보내면 목표가 거부되고, **이유는 제어기 로그에만** 나온다

## 4. 도달성과 좌표
- UR 손목은 옆으로 약 0.13 m 튀어나와 있다. 장애물에 붙은 자세 목표는 IK 해 자체가 충돌해 `Unable to solve`가 난다. 계획 시간을 늘려도 안 풀린다 → 목표를 장애물에서 띄운다
- `base`와 `base_link`는 z축 180° 차이다(x, y 부호 반대). 직접 계산한 FK와 TF를 비교할 때 프레임을 맞춘다

## 5. 그리퍼와 Pick-and-Place (Gazebo)
- 안정성이 우선이면 흡착(gz `DetachableJoint`)으로 시작한다. 마찰 파지는 Gazebo에서 불안정하다
- Gazebo는 고정 관절을 합친다 → DetachableJoint `parent_link`는 `tool0`가 아니라 `wrist_3_link`
- DetachableJoint는 **시작할 때 이미 붙어 있다.** 시작 직후 detach부터 보낸다
- 흡착컵에 collision을 넣으면 SRDF에 예외가 없어 자기 충돌이 난다 → 시각 모델만 두고 MoveIt에는 부착 물체(attached object)로 알린다

## 6. 결과 확인
- 동작 순서가 끝난 것과 물체가 옮겨진 것은 다르다. 물체 위치는 Gazebo에서 직접 읽는다
  - `ros_gz_bridge`의 Pose_V→TFMessage 변환은 이름을 잃는다(child_frame_id '') → 물체에 OdometryPublisher를 붙이거나 `gz topic -e -t /world/<world>/pose/info`를 파싱
  - gz 텍스트 출력은 값이 0인 필드를 생략한다. 파서는 없는 필드를 0으로 둔다
- 위치 판정은 계약값(예: 목표 2 cm 이내, 6 cm 이상 들림)으로, 예시와 다른 위치 조합 2개 이상에서 확인한다
