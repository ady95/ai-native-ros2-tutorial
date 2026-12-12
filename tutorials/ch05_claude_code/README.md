# 05. Claude Code와 ROS 2 개발 환경

5장 실습 자료입니다.

| 파일 | 내용 | 책 |
|---|---|---|
| `CLAUDE.md` | ROS 2 작업 공간 규칙 예시 (셸, 빌드·테스트, 프로세스 정리, 금지 사항) | 05-3 |
| `.claude/settings.json` | 권한 규칙 예시 (자주 쓰는 명령 허용, 위험한 명령 차단) | 05-3 |
| `src/hello_ros/` | Claude Code가 만든 패키지: `hello_pub`(05-2), `hello_sub`와 단위 테스트(05-3) | 05-2, 05-3 |

## 새 작업 공간에 규칙 복사하기

```bash
mkdir -p ~/work/claude_ws/src && cd ~/work/claude_ws
cp ~/work/ai-native-ros2-tutorial/tutorials/ch05_claude_code/CLAUDE.md .
cp -r ~/work/ai-native-ros2-tutorial/tutorials/ch05_claude_code/.claude .
```

## 예제 패키지 빌드·테스트

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch05_claude_code
source /opt/ros/jazzy/setup.bash
colcon build && colcon test && colcon test-result --verbose
source install/setup.bash
ros2 run hello_ros hello_pub     # 다른 터미널에서 ros2 run hello_ros hello_sub
```

검증 환경: Ubuntu 24.04, ROS 2 Jazzy, Claude Code 2.1 (claude-sonnet-5-5).
