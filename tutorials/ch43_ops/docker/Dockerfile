# 43-2: 41장 순찰 시스템(TB3 + scan_guard + Nav2)을 한 이미지로 묶는다.
# 빌드(실습 저장소의 tutorials 폴더를 빌드 문맥으로):
#   cd ~/work/ai-native-ros2-tutorial/tutorials
#   docker build -f ch43_ops/docker/Dockerfile -t tb3-patrol:43 .
# 실행(GPU 렌더링):
#   docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -v "$PWD/out:/ws/ch43_ops/results" tb3-patrol:43 run1

# (1) 기반 이미지는 태그가 아니라 다이제스트로 고정한다. 태그(jazzy-ros-base)는 다시 빌드될 때마다 내용이 바뀐다
FROM ros:jazzy-ros-base@sha256:72ddfbf080e5aa3f12270626523dbfd8f38a2becb494ef19d40850196bf33adb

# (2) ROS apt 저장소는 최신판만 남긴다. 날짜별 스냅숏 저장소를 쓰면 몇 달 뒤에도 같은 판이 깔린다
#     스냅숏 서명 키는 받은 뒤 전체 지문을 ROS 문서에 적힌 값과 비교하고, 이 저장소에만 쓴다(Signed-By)
ARG ROS_SNAPSHOT=2026-11-16
ARG ROS_SNAPSHOT_KEY=4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA
RUN curl -fsSL "https://keyserver.ubuntu.com/pks/lookup?op=get&search=0x$ROS_SNAPSHOT_KEY" -o /tmp/snap.asc \
 && test "$(gpg --show-keys --with-colons /tmp/snap.asc | awk -F: '$1=="fpr"{print $10; exit}')" = "$ROS_SNAPSHOT_KEY" \
 && gpg --dearmor < /tmp/snap.asc > /usr/share/keyrings/ros-snapshots.gpg && rm /tmp/snap.asc \
 && printf 'Types: deb\nURIs: http://snapshots.ros.org/jazzy/%s/ubuntu\nSuites: noble\nComponents: main\nSigned-By: /usr/share/keyrings/ros-snapshots.gpg\n' \
      "$ROS_SNAPSHOT" > /etc/apt/sources.list.d/ros2.sources \
 && apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-turtlebot3-gazebo \
      ros-jazzy-turtlebot3-navigation2 \
      ros-jazzy-diagnostic-updater \
      ros-jazzy-rmw-cyclonedds-cpp \
 && rm -rf /var/lib/apt/lists/*

# (3) 소스는 마지막에 복사한다. 코드만 바뀌면 위의 설치 층은 캐시에서 재사용된다
WORKDIR /ws
COPY 01_common_robots/turtlebot3 01_common_robots/turtlebot3
COPY ch24_nav2/src ch24_nav2/src
COPY ch41_bag/src ch41_bag/src
COPY ch41_bag/config ch41_bag/config
RUN . /opt/ros/jazzy/setup.sh \
 && cd ch41_bag && colcon build --base-paths src ../ch24_nav2/src \
 && rm -rf build log \
 && dpkg-query -W 'ros-jazzy-*' > /ws/versions.txt
COPY ch43_ops/*.sh ch43_ops/*.py ch43_ops/

# (4) 실행 인자는 결과 이름. 환경 변수(COMPOSITION, PERF, HEALTH, FAULT …)는 run_patrol.sh와 같다
ENV ROS_DOMAIN_ID=43
ENTRYPOINT ["/ws/ch43_ops/run_patrol.sh"]
CMD ["run"]
