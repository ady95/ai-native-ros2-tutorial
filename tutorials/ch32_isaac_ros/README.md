# 32. NVIDIA Isaac ROS와 GPU 가속

Isaac ROS 4.6(ROS 2 Jazzy 지원 마지막 릴리스)의 GPU AprilTag 검출을 Docker 컨테이너에서 실행하고,
같은 rosbag으로 CPU 구현(`apriltag_ros`)과 처리량·자원 사용량을 비교합니다.

요구 사항: Ubuntu 24.04, Ampere 이상 NVIDIA GPU(8 GB 이상), 드라이버 595 이상(CUDA 13.2),
Docker + NVIDIA Container Toolkit, 디스크 32 GB 이상.

| 파일 | 내용 |
|---|---|
| `download_assets.sh` | NGC에서 apriltag 예제 rosbag 받기 (32-2) |
| `replay.py` | rosbag 영상을 메모리에 올려 정해진 주기로, 현재 시각을 붙여 재생 (32-3) |
| `tag_bench.py` | 검출 결과 주기·지연(p50/p95)·노드 CPU 사용률·GPU 사용률 측정 (32-3) |
| `run_compare.sh` | 입력 주기별로 GPU / CPU 1스레드 / CPU 4스레드 비교 (32-3) |

## 호스트 준비 (한 번)

```bash
k=/usr/share/keyrings/nvidia-isaac-ros.gpg
curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | sudo gpg --dearmor -o $k
echo "deb [signed-by=$k] https://isaac.download.nvidia.com/isaac-ros/release-4.6 noble main" \
  | sudo tee /etc/apt/sources.list.d/nvidia-isaac-ros.list
sudo apt update && sudo apt install isaac-ros-cli
sudo isaac-ros init docker
```

## 실행

```bash
export ISAAC_ROS_WS=~/workspaces/isaac_ros-dev     # 반드시 먼저 지정
mkdir -p $ISAAC_ROS_WS/src
cp ~/work/ai-native-ros2-tutorial/tutorials/ch32_isaac_ros/*.{sh,py} $ISAAC_ROS_WS/
cd $ISAAC_ROS_WS && ./download_assets.sh
isaac-ros activate                                  # 컨테이너 셸로 들어감

# --- 컨테이너 안 ---
sudo apt update
sudo apt install -y ros-jazzy-isaac-ros-apriltag ros-jazzy-isaac-ros-examples ros-jazzy-apriltag-ros
cd $ISAAC_ROS_WS && ./run_compare.sh 15 30 60 120  # 결과: results/compare.jsonl
```
