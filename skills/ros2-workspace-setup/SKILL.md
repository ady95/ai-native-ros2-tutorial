---
name: ros2-workspace-setup
description: ROS 2 Jazzy 작업 공간 준비, 환경 확인, 패키지 골격(ament_python/ament_cmake), colcon build/test 실행. ROS 2 패키지를 새로 만들거나 빌드·테스트가 안 될 때 사용한다.
---

# ROS 2 작업 공간 준비 (Jazzy, Ubuntu 24.04)

## 1. 셸 환경부터 확인

```bash
source /opt/ros/jazzy/setup.bash      # zsh라면 setup.zsh
echo $ROS_DISTRO                      # jazzy
which python3                         # /usr/bin/python3 이어야 한다
```

- conda가 켜져 있으면(`(base)`) python3가 conda를 가리켜 rclpy import·빌드가 깨진다 → `conda deactivate`
- 셸 스크립트에서 `set -u`를 쓰지 않는다. `setup.bash`가 `AMENT_TRACE_SETUP_FILES unbound`로 실패한다
- 비대화형 SSH 명령은 로그인 셸(zsh 등)로 실행될 수 있다 → `bash -c "source ...; ..."`로 감싼다
- 같은 기계에서 여러 실험을 돌리면 서로 섞인다. 실행마다 격리한다
  - `export ROS_DOMAIN_ID=<0~101 중 하나>`
  - Gazebo: `export GZ_PARTITION=<고유 이름>`, `export GZ_IP=127.0.0.1` (멀티캐스트 경고 방지)

## 2. ament_python 패키지 골격

```text
<ws>/src/<pkg>/
  package.xml            # <build_type>ament_python</build_type>, exec_depend에 쓰는 패키지 전부
  setup.py               # entry_points console_scripts, data_files에 launch·config
  setup.cfg              # script_dir/install_scripts = $base/lib/<pkg>  (없으면 ros2 run이 못 찾는다)
  resource/<pkg>         # 빈 파일 (ament index 등록)
  <pkg>/__init__.py
  <pkg>/<node>.py
  launch/*.launch.py
  config/*.yaml
  test/test_*.py
```

`setup.py`의 `data_files`에 launch·config를 넣지 않으면 `ros2 launch <pkg> x.launch.py`가 파일을 못 찾는다.

```python
('share/' + package_name + '/launch', glob('launch/*.launch.py')),
('share/' + package_name + '/config', glob('config/*.yaml')),
```

## 3. 빌드와 테스트

```bash
cd <ws>
colcon build --packages-select <pkg>
source install/setup.bash            # 새 터미널마다 다시
colcon test --packages-select <pkg>
colcon test-result --all --verbose   # 실패 원인은 여기서 본다. colcon test의 종료 코드만 보면 안 된다
```

- 테스트는 ROS 없이 도는 순수 함수 단위 테스트부터 만든다(로직을 노드 밖 모듈로 분리)
- `ament_flake8`·`ament_pep257` 린터 테스트를 템플릿째 넣으면 스타일 위반으로 실패할 수 있다. 넣는다면 통과시킨다

## 4. 실행 확인 습관

- `ros2 run`/`ros2 launch` 전에 `install/setup.bash`를 불러왔는지 확인 (`Package '<pkg>' not found`)
- `ros2 control ...`, `ros2 topic echo` 같은 대기형 CLI에는 `timeout 15`를 붙인다. 대상이 없으면 끝없이 기다린다
- `ros2 topic list`가 일부 토픽을 늦게 보여 줄 수 있다. 형식을 알면 `ros2 topic echo --once <topic> <type>`으로 확인
