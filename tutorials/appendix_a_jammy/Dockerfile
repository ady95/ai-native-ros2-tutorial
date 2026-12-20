# 부록 A·B: 책 실습(Gazebo·Nav2·MoveIt 2·UR·TurtleBot3)을 컨테이너에서 돌리는 이미지
# Ubuntu 22.04처럼 Jazzy 바이너리가 없는 호스트에서 쓴다.
#   docker build -t book-ros:jazzy .
#   docker build -t book-ros:lyrical --build-arg ROS_DISTRO=lyrical .   (부록 B)
ARG ROS_DISTRO=jazzy
FROM osrf/ros:${ROS_DISTRO}-desktop
ARG ROS_DISTRO

# FASTDDS_BUILTIN_TRANSPORTS: 같은 PC의 다른 컨테이너·호스트와 공유 메모리 대신 UDP로 통신 (04-5)
# NVIDIA_DRIVER_CAPABILITIES=all: --gpus all로 띄울 때 그래픽(EGL) 라이브러리까지 넣어 달라는 뜻.
#   기본값(compute,utility)이면 GPU가 보여도 Gazebo 센서는 CPU 렌더링으로 돈다
ENV FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    NVIDIA_DRIVER_CAPABILITIES=all

# upgrade: 기반 이미지가 몇 달 묵었으면 이미 깔린 핵심 라이브러리가 새 패키지보다 오래돼
#   실행 중 "symbol lookup error"로 죽는다 (부록 B 실측). 설치 전에 먼저 올린다
RUN apt-get update && apt-get upgrade -y && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-ros-gz \
      ros-${ROS_DISTRO}-gz-ros2-control \
      ros-${ROS_DISTRO}-ros2-controllers \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-navigation2 \
      ros-${ROS_DISTRO}-nav2-bringup \
      ros-${ROS_DISTRO}-nav2-minimal-tb3-sim \
      ros-${ROS_DISTRO}-slam-toolbox \
      ros-${ROS_DISTRO}-turtlebot3-gazebo \
      ros-${ROS_DISTRO}-moveit \
      ros-${ROS_DISTRO}-moveit-resources-panda-moveit-config \
      ros-${ROS_DISTRO}-ur-simulation-gz \
      ros-${ROS_DISTRO}-ur-moveit-config \
      mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# NVIDIA EGL 등록 파일. NVIDIA Container Toolkit이 라이브러리(libEGL_nvidia)는 넣어 주지만
# 이 파일이 없으면 EGL이 Mesa만 찾아서 Gazebo 센서가 CPU로 렌더링된다. GPU가 없으면 무시된다
RUN echo '{"file_format_version":"1.0.0","ICD":{"library_path":"libEGL_nvidia.so.0"}}' \
      > /usr/share/glvnd/egl_vendor.d/10_nvidia.json

# 이미지에 있는 ubuntu 사용자(UID 1000)로 실행해 마운트한 폴더에 root 파일이 생기지 않게 한다
USER ubuntu
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/ubuntu/.bashrc
WORKDIR /ws
