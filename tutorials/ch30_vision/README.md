# 30. OpenCV·YOLO와 ROS 2

카메라 영상을 ROS 2 토픽으로 받아 OpenCV 색 분할과 YOLO로 물체를 찾고,
결과를 `vision_msgs/Detection2DArray`로 발행합니다.

| 파일 | 내용 |
|---|---|
| `src/vision_basics/worlds/vision_world.sdf` | 카메라 받침대 + 색 상자 3개 + Gazebo Fuel 물체(사람·의자·소화전·정지 표지판·자동차) |
| `src/vision_basics/launch/vision_world.launch.py` | 월드(Headless) + 브리지 + 카메라 TF |
| `vision_basics/image_probe.py` | 이미지 메시지 구성 확인, 첫 장면 PNG 저장 (30-1) |
| `vision_basics/color.py`, `color_detector.py` | HSV 색 분할 함수와 노드 (30-2) |
| `vision_basics/yolo_detector.py` | YOLO 추론 노드 (30-3) |
| `yolo_bench.py` | ROS 없이 YOLO 추론 시간 측정 (CPU/GPU) |

## 빌드

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch30_vision
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result --verbose
source install/setup.bash
```

`vision_msgs`가 없으면 `sudo apt install ros-jazzy-vision-msgs`.
월드의 Fuel 모델은 처음 실행할 때 인터넷에서 내려받아 `~/.gz/fuel`에 저장합니다.

## 실행

```bash
# 터미널 1: 월드
ros2 launch vision_basics vision_world.launch.py

# 터미널 2: 영상 확인 (30-1)
ros2 run vision_basics image_probe --ros-args -r image:=/camera/image -p save_path:=frame.png

# 터미널 2: 색 분할 (30-2)
ros2 run vision_basics color_detector --ros-args -r image:=/camera/image \
  -p labels:="[red,green,blue]" -p max_per_label:=3 -p publish_debug_image:=true
ros2 topic echo --once /detections
```

## YOLO (30-3)

ultralytics는 apt 패키지가 없으므로 가상 환경에 설치합니다. ROS 2의 `cv_bridge`는 NumPy 1.x로
빌드되어 있으므로 NumPy를 2 미만으로 고정하고, pip가 함께 설치한 `opencv-python`은 지워
시스템 OpenCV를 쓰게 합니다.

```bash
python3 -m venv --system-site-packages ~/venvs/yolo
~/venvs/yolo/bin/pip install ultralytics
~/venvs/yolo/bin/pip install "numpy<2"
~/venvs/yolo/bin/pip uninstall -y opencv-python

# 추론 시간 측정 (모델은 처음 실행할 때 내려받음)
~/venvs/yolo/bin/python yolo_bench.py frame.png --models yolo11n.pt yolo11s.pt

# 노드 실행: ros2 run은 시스템 python3로 실행되므로 가상 환경 경로를 알려 준다
PYTHONPATH=~/venvs/yolo/lib/python3.12/site-packages:$PYTHONPATH \
  ros2 run vision_basics yolo_detector --ros-args -r image:=/camera/image \
  -p model:=yolo11n.pt -p device:=cuda:0
```

ultralytics(코드와 사전 학습 모델)는 AGPL-3.0 라이선스입니다. 배포·서비스에 쓰기 전에 라이선스 조건을 확인하세요.
