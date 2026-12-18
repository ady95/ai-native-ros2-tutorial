# 43. 성능 최적화·배포·운영

41장 순찰 시스템(TurtleBot3 + scan_guard + Nav2)을 대상으로 성능을 재고, Docker 이미지로 묶고, CI에서 돌리고, 상태를 감시합니다.
먼저 `../ch41_bag`을 빌드해 두어야 합니다(41장 README 참고).

| 파일 | 절 | 내용 |
|---|---|---|
| `run_patrol.sh` | 전체 | 순찰 실행기. 환경 변수로 측정·감시·장애 주입을 켭니다 |
| `perf_probe.py` | 43-1 | 같은 `GZ_PARTITION`의 프로세스별 CPU·RSS와 RTF |
| `clock_cost.sh` | 43-1 | `use_sim_time`(/clock 구독) 비용 측정 |
| `docker/Dockerfile` | 43-2 | 다이제스트·ROS 스냅숏으로 판을 고정한 실행 이미지 |
| `../../.github/workflows/ch43-sim-test.yml` | 43-3 | 단위 시험 → 이미지 빌드 → GPU 없는 순찰 → 판정 → 결과 보관 |
| `ci_judge.py` | 43-3 | 결과 폴더를 읽어 통과/실패 결정, 작업 요약 작성 |
| `health_monitor.py` | 43-4 | `/diagnostics` 상태 감시(스캔 주기·끊김·지연·frame, odom, Nav2 활성) |
| `diag_logger.py` | 43-4 | 상태 수준이 바뀐 순간만 JSON Lines로 기록 |

## 사용법

```bash
cd ~/work/ai-native-ros2-tutorial/tutorials/ch43_ops
PERF=1 ./run_patrol.sh perf_comp                    # 43-1 기준 측정
COMPOSITION=False PERF=1 ./run_patrol.sh perf_nocomp # 노드별 CPU
GUARD_SIMTIME=false PERF=1 ./run_patrol.sh perf_guardoff
./clock_cost.sh clock1
HEALTH=1 FAULT=drop START=40 POST_S=20 ./run_patrol.sh health_drop   # 43-4

cd ..   # tutorials/
docker build -f ch43_ops/docker/Dockerfile -t tb3-patrol:43 .
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e PERF=1 -e HEALTH=1 \
  -v ~/ch43_out:/ws/ch43_ops/results tb3-patrol:43 gpu1
```

결과는 `results/<이름>/`(이미지에서는 마운트한 폴더)에 `mission.json`, `perf.json`, `health.jsonl`, 로그로 남습니다.

## 실측 요약 (2026-12)

| 항목 | 값 |
|---|---|
| 순찰 1회 CPU 합계 (composition / 노드별 프로세스) | 644~664 % / 825~826 % |
| 아무 일 없는 노드의 `use_sim_time` 비용 (Python / C++) | 76 % / 14 % |
| `scan_guard`의 `use_sim_time` 끔 | 74 % → 2 % |
| 이미지 크기 / 첫 빌드 / 소스만 바꾼 재빌드 | 4.09 GB / 6분 53초 / 6초 |
| GitHub Actions 러너(4 vCPU, GPU 없음) | RTF 0.31~0.51, 순찰 4/4 |
| 감시: drop / delay / frame / Nav2 종료 | ERROR 1.06초 / WARN 0.52초 지연 / ERROR 즉시 / ERROR 3.2초 |

주의: `COMPOSITION=False`에서는 `map:=` 인자보다 TurtleBot3 파라미터 파일의 `yaml_filename`이 우선해, 실행기가 파라미터 사본에 지도 절대 경로를 넣습니다.
