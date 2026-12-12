# 29장. 카메라 기반 Pick-and-Place

Pick-and-Place 본체는 [`../01_common_robots/ur/pick_place`](../01_common_robots/ur/pick_place/README.md)에 있습니다.
이 폴더는 29-4의 **독립 관찰 판정**과 **고장 주입** 예제입니다.

```bash
python3 -m pytest -q test_gz_observer.py   # 관찰자 파싱·판정 단위 테스트(Gazebo 불필요)
./run_observed.sh 3 none                   # 정상 3회
./run_observed.sh 1 no_suction             # 흡착 명령 누락
./run_observed.sh 1 offset                 # 놓을 위치를 3 cm 잘못 앎
```

| 파일 | 내용 |
|---|---|
| `fault_run.py` | `pick_place_check.py`를 불러 고장 하나를 넣어 실행 |
| `gz_observer.py` | ROS 없이 `gz topic`으로 상자 위치를 읽어 과제 명세의 목표와 비교 |
| `summarize.py` | 로봇 단계 / 점검 코드 / 독립 관찰 판정을 한 표로 |

실측 결과

| 회차 | 로봇 단계 | 점검 코드 | 독립 관찰 | 관찰 오차 |
|---|---|---|---|---|
| none ×3 | OK | OK | OK | 0.0 mm |
| no_suction | OK | 실패 | 실패 | 500 mm |
| offset | OK | OK | 실패 | 30 mm |

`offset`은 점검 코드가 로봇 코드와 같은 (잘못된) 목표를 기준으로 써서 속습니다. 관찰 경로뿐 아니라 비교 기준도 독립이어야 합니다.
