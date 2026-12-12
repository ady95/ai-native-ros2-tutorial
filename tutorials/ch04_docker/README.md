# 04. Docker·Dev Container로 ROS 2 Jazzy 쓰기

04-5절 실습 자료입니다.

| 파일 | 내용 |
|---|---|
| `.devcontainer/Dockerfile` | `ros:jazzy-ros-base` + 예제 노드, UDP 전송 고정, UID 1000 사용자 |
| `.devcontainer/devcontainer.json` | VS Code Dev Containers 설정 (호스트 네트워크·IPC 공유) |

## 이미지 만들고 실행하기

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch04_docker
docker build -t jazzy-dev -f .devcontainer/Dockerfile .devcontainer
docker run -it --rm --net=host --ipc=host -v "$PWD":/ws jazzy-dev
```

호스트 사용자의 UID가 1000이 아니면(`id -u`로 확인) `--user "$(id -u):$(id -g)"`를 더합니다.

## 컨테이너와 호스트가 통신하지 않을 때

같은 PC에서 컨테이너(root)와 호스트(일반 사용자)가 통신하면, 토픽 목록은 보이는데 메시지가 오지 않을 수 있습니다.
Fast DDS의 공유 메모리 전송 때문입니다. 다음 중 하나로 해결합니다.

- 컨테이너에 `-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (이 Dockerfile의 기본값)
- `--ipc=host`와 함께 호스트와 같은 사용자(`--user "$(id -u):$(id -g)"`)로 실행

검증 환경: Ubuntu 24.04, Docker 29.10, `ros:jazzy-ros-base` (2026-12).
