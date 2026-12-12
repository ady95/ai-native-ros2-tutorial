# 31. RGB-D 기반 3D 위치 인식

Gazebo의 RGB-D 카메라로 깊이 영상과 포인트 클라우드를 받고, 2D 인식 결과(30장)의 픽셀을
3D 위치로 바꿔 TF 좌표계 `object_<라벨>`로 방송합니다.

| 파일 | 내용 |
|---|---|
| `src/depth_basics/worlds/depth_world.sdf` | 높이 0.9 m RGB-D 카메라 + 0.1 m 색 상자 3개 |
| `src/depth_basics/launch/depth_world.launch.py` | 월드 + 브리지 + 카메라 TF (`localize:=true`면 색 인식·3D 위치 노드까지) |
| `depth_basics/geometry.py` | 역투영·투영·TF 적용 순수 함수 (단위 테스트 대상) |
| `depth_basics/depth_probe.py` | 깊이 영상·포인트 클라우드 구성 확인 (31-1) |
| `depth_basics/object_localizer.py` | Detection2DArray + 깊이 → 3D 위치, TF 방송 (31-2, 31-3) |
| `measure_accuracy.py`, `run_accuracy.sh` | 상자를 무작위로 옮기며 추정 오차 측정 (31-2) |
| `pick_target.py` | TF로 물체 위치를 읽고 오래된 값은 거부 (31-3) |

## 빌드 (30장 작업 공간을 먼저 빌드)

```bash
source /opt/ros/jazzy/setup.bash
source ~/work/ai-native-ros2-tutorial/tutorials/ch30_vision/install/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch31_depth
colcon build && colcon test && colcon test-result --verbose
source install/setup.bash
```

## 실행

```bash
# 31-1: 깊이 영상과 포인트 클라우드
ros2 launch depth_basics depth_world.launch.py            # 터미널 1
ros2 run depth_basics depth_probe --ros-args -p u:=500 -p v:=400   # 터미널 2

# 31-2: 정확도 측정 (표면 그대로 / 광선 방향으로 5 cm 안쪽)
./run_accuracy.sh 0.0 10
./run_accuracy.sh 0.05 10

# 31-3: 물체 좌표계
ros2 launch depth_basics depth_world.launch.py localize:=true object_radius:=0.05   # 터미널 1
ros2 run tf2_ros tf2_echo world object_red --ros-args -p use_sim_time:=true          # 터미널 2
python3 pick_target.py red --watch 10
```

주의: Gazebo가 내는 `/rgbd_camera/points`는 `frame_id`가 광학 좌표계로 찍혀 있지만,
점 좌표는 카메라 몸체 기준(x 앞, y 왼쪽, z 위)입니다(31-1).
