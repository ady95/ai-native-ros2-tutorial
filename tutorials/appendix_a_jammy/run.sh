#!/usr/bin/env bash
# 실습 저장소 전체를 /ws에 마운트하고 컨테이너 안에서 명령을 실행한다 (부록 A·B·C).
# 사용법: ./run.sh [옵션] [명령...]        명령이 없으면 대화형 셸
#   --image 이름   사용할 이미지 (기본 book-ros:jazzy)
#   --no-gpu       GPU를 넘기지 않는다 (CPU 소프트웨어 렌더링, 부록 C)
#   --cpus N       CPU 코어 수 제한 (부록 C)
#   --x11          호스트의 X 화면(DISPLAY)으로 GUI를 띄운다
# 예: ./run.sh tutorials/00_env_check/run_check.sh
IMAGE=book-ros:jazzy
GPU=(--gpus all)
EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --image) IMAGE="$2"; shift 2 ;;
    --no-gpu) GPU=(); shift ;;
    --cpus) EXTRA+=(--cpus "$2"); shift 2 ;;
    --x11) EXTRA+=(-e DISPLAY="$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix); shift ;;
    *) break ;;
  esac
done
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
TTY=(); [ -t 0 ] && TTY=(-it)
# --net=host: 호스트·다른 컨테이너와 DDS 발견 / --ipc=host: Gazebo·RViz2의 공유 메모리
exec docker run --rm "${TTY[@]}" --net=host --ipc=host "${GPU[@]}" "${EXTRA[@]}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e HOME=/home/ubuntu \
  -v "$REPO":/ws -w /ws "$IMAGE" bash -c "source /opt/ros/\$ROS_DISTRO/setup.bash; ${*:-bash}"
