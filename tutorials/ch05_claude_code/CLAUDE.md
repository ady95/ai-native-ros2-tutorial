# 작업 공간 규칙 (ROS 2 Jazzy)

이 폴더는 ROS 2 Jazzy colcon 작업 공간이다. 패키지는 src/ 아래에 둔다.

## 셸
- 로그인 셸이 zsh일 수 있다. ROS 2 명령은 항상 `bash -c '...'` 안에서 실행하고,
  `source /opt/ros/jazzy/setup.bash`와 `source install/setup.bash`를 먼저 부른다.
- conda 환경이 켜져 있으면 끄고 시스템 python3를 쓴다.

## 빌드와 테스트
- 코드를 고치면 `colcon build` 후 `colcon test`와 `colcon test-result --verbose`로 확인한다.
- 새 기능에는 pytest 단위 테스트를 함께 만든다. ROS 통신 없이 돌 수 있는 로직은 함수로 분리해 시험한다.
- package.xml과 setup.py의 maintainer는 `ROS 2 Learner <you@example.com>`으로 쓴다. git 설정의 이름·메일을 넣지 않는다.

## 실행과 정리
- 이 작업 공간의 통신은 환경 변수 ROS_DOMAIN_ID로 격리되어 있다. 값을 바꾸지 않는다.
- 노드를 띄울 때는 `setsid`로 새 프로세스 그룹을 만들고, 끝낼 때 `kill -INT -- -<PGID>`로 그 그룹만 끈다.
- `pkill -f`, `killall`은 쓰지 않는다. 다른 사람이 띄운 프로세스까지 죽인다.
- 임시 파일은 /tmp가 아니라 작업 공간의 .tmp/ 에 둔다.

## 금지
- sudo, apt, pip install로 시스템을 바꾸지 않는다. 필요한 패키지가 없으면 멈추고 알린다.
- git push, 원격 서버 접속을 하지 않는다.
