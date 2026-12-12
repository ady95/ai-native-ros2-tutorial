# 06. Workspace와 Package

작업 공간 하나에 Python 패키지와 C++ 패키지를 하나씩 둔 예제입니다 (책 06장).

| 패키지 | 형식 | 내용 |
|---|---|---|
| `hello_py` | ament_python | 파라미터로 받은 이름에 주기적으로 인사하는 노드, launch·YAML 설치, pytest |
| `hello_cpp` | ament_cmake | 유니사이클 모델 위치 적분 라이브러리, 그것을 쓰는 노드, gtest |

## 빌드·테스트

```bash
cd tutorials/ch06_workspace
source /opt/ros/jazzy/setup.bash
colcon build
colcon test && colcon test-result --all     # 27 tests, 0 failures, 5 skipped
source install/setup.bash
```

## 실행

```bash
ros2 launch hello_py greeter.launch.py                       # Hello, TurtleBot3! (1) ...
ros2 run hello_py greeter_node --ros-args -p name:=UR5e
ros2 run hello_cpp unicycle_node --ros-args -p v:=0.2 -p w:=0.0
ros2 topic echo /pose_text
```

## 알아 둘 점

- `~/.local/bin`에 uv 등이 설치한 다른 Python이 있거나 conda가 켜져 있으면 C++ 패키지 빌드가
  `No module named 'catkin_pkg'`로 실패합니다. `conda deactivate`, 또는
  `colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`.
- `colcon test`는 테스트가 실패해도 종료 코드 0입니다. 판정은 `colcon test-result`로 합니다.
