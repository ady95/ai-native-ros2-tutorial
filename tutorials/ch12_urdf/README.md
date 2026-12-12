# 12. URDF와 Xacro

| 파일 | 내용 | 쓰는 절 |
|---|---|---|
| `urdf_summary.py` | URDF의 링크·조인트 수, 조인트 종류, 관절 한계를 표로 출력 | 12-1, 12-3 |
| `simple_bot.urdf.xacro` | 바퀴 두 개짜리 단순 로봇. property·macro·arg 예제 | 12-2 |
| `inspect_models.sh` | TurtleBot3(waffle_pi)와 UR5e를 URDF로 펼쳐 점검 | 12-3 |

```bash
source /opt/ros/jazzy/setup.bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch12_urdf

# 12-2: Xacro 펼치기
xacro simple_bot.urdf.xacro > /tmp/simple_bot.urdf
xacro simple_bot.urdf.xacro wheel_radius:=0.08 > /tmp/simple_bot_big.urdf
check_urdf /tmp/simple_bot.urdf

# 12-3: 공통 로봇 모델 점검 (결과는 results/)
./inspect_models.sh
```

필요 패키지: `ros-jazzy-xacro`, `ros-jazzy-urdfdom`(check_urdf, urdf_to_graphviz),
`ros-jazzy-turtlebot3-description`, `ros-jazzy-ur-description`.
