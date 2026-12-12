# ROS 2 Jazzy 개발 컨테이너 (04-5절)
FROM ros:jazzy-ros-base

# 같은 PC의 호스트와 통신할 때 공유 메모리 전송을 쓰지 않고 UDP로 보낸다.
# (root 컨테이너와 일반 사용자 호스트 사이에서는 토픽이 보여도 메시지가 오지 않는다)
ENV FASTDDS_BUILTIN_TRANSPORTS=UDPv4

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-demo-nodes-cpp ros-jazzy-demo-nodes-py \
    && rm -rf /var/lib/apt/lists/*

# Ubuntu 24.04 이미지에는 UID 1000인 ubuntu 사용자가 있다. 호스트 사용자와 UID를 맞춰
# 마운트한 폴더에 root 소유 파일이 생기지 않게 한다.
USER ubuntu
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /home/ubuntu/.bashrc
WORKDIR /ws
