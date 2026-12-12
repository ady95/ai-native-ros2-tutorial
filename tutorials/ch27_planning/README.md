# 27장. 역기구학과 모션 플래닝

먼저 `../ch26_moveit`에서 `colcon build`를 합니다(`moveit_basics` 사용).

```bash
./run.sh plan_goals.py --n 10   # 같은 목표를 관절/자세/경로 제약/Pilz PTP/Pilz LIN으로 10번씩 계획만
./run.sh diagnose.py --n 10     # 닿지 않는 목표, 벽 옆 목표(0.25 m, 0.30 m)로 IK와 계획을 나눠 진단
```

결과는 `results/<스크립트 이름>.txt`, move_group 로그는 `results/<스크립트 이름>_launch.log`에 남습니다.

실측 요약(10회씩)

| 경우 | 결과 |
|---|---|
| 관절·자세 목표(OMPL) | 10/10, 계획 약 25 ms |
| 자세 목표 + 공구 방향 경로 제약 | 4/10, 실패 시 제한 시간 10 s를 다 씀 |
| Pilz PTP / LIN | 10/10, 계획 4~5 ms, 매번 같은 궤적 |
| 닿지 않는 목표(1.2 m) | IK NO_IK_SOLUTION 10/10, 계획 결과는 FAILURE |
| 벽 옆 0.25 m / 0.30 m | 계획 4/10 / 9/10 |
