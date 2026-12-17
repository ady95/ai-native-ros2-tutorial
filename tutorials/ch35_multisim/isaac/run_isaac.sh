#!/usr/bin/env bash
# 35장: Isaac Sim 6.2 컨테이너를 Headless로 띄워 ur5e_topic_bridge.py를 실행한다 (33장과 같은 구성).
# 사용법: ./run_isaac.sh [ur5e_topic_bridge.py 인자...]      예) ./run_isaac.sh --realtime --duration 600
#   ISAAC_CACHE  캐시·로그 폴더 (기본 ~/docker/isaac-sim)
#   ROS_DOMAIN_ID 기본 0. ROS 2 쪽 터미널과 같아야 한다.
set -e
cd "$(dirname "$0")"
C="${ISAAC_CACHE:-$HOME/docker/isaac-sim}"
mkdir -p "$C"/cache/{main,computecache,kit} "$C"/{logs,config,data,pkg}
# 컨테이너 사용자(1234)가 쓸 수 있어야 캐시가 남는다. 남지 않으면 매번 셰이더를 다시 컴파일한다.
chmod -R a+rwX "$C" 2>/dev/null || true

exec docker run --rm --name isaac-sim-ch35 --entrypoint bash --gpus all \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  --network=host -u 1234:1234 \
  -v "$C"/cache/main:/isaac-sim/.cache:rw \
  -v "$C"/cache/computecache:/isaac-sim/.nv/ComputeCache:rw \
  -v "$C"/cache/kit:/isaac-sim/kit/cache:rw \
  -v "$C"/logs:/isaac-sim/.nvidia-omniverse/logs:rw \
  -v "$C"/config:/isaac-sim/.nvidia-omniverse/config:rw \
  -v "$C"/data:/isaac-sim/.local/share/ov/data:rw \
  -v "$C"/pkg:/isaac-sim/.local/share/ov/pkg:rw \
  -v "$PWD":/work:ro \
  nvcr.io/nvidia/isaac-sim:6.2.0 -c "./python.sh /work/ur5e_topic_bridge.py $*"
