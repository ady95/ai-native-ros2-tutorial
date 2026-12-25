"""정지 과정 계산 (ROS 의존 없음). 표본은 (시각 s, 목표 위치, 실제 위치, 실제 속도)의 목록."""


def lag_seconds(samples, speed):
    """등속 구간의 등가 지연: (목표 - 실제) / 속도의 중앙값."""
    lags = sorted((s[1] - s[2]) / speed for s in samples)
    return lags[len(lags) // 2]


def find_switch(samples, speed, gap=0.001, hold=3):
    """목표가 등속 직선에서 gap(rad) 넘게, hold번 연속으로 벗어나기 시작한 표본 번호. 없으면 None."""
    t0, r0 = samples[0][0], samples[0][1]
    run = 0
    for i, s in enumerate(samples):
        run = run + 1 if abs(s[1] - (r0 + speed * (s[0] - t0))) > gap else 0
        if run == hold:
            return i - hold + 1
    return None


def stop_metrics(samples, k, still=0.01):
    """k번째 표본에서 정지 명령으로 바뀌었을 때의 정지 시간, 더 간 거리, 최대 감속도."""
    t0, p0, v0 = samples[k - 1][0], samples[k - 1][2], samples[k - 1][3]
    sign = 1.0 if v0 >= 0 else -1.0
    after = samples[k:]
    moving = [s[0] for s in after if abs(s[3]) > still]
    travel = [sign * (s[2] - p0) for s in after]
    decel = [sign * (a[3] - b[3]) / (b[0] - a[0])
             for a, b in zip(samples[k - 1:], samples[k:])]
    speed = [sign * s[3] for s in after]
    low = min(range(len(speed)), key=lambda i: speed[i] if after[i][0] - t0 < 0.05 else 1e9)
    return {
        'speed_before': abs(v0),
        'stop_time': (moving[-1] - t0) if moving else 0.0,
        'travel': travel[-1],
        'overshoot': max(travel) - travel[-1],
        'peak_decel': max(decel),
        'min_speed_first_50ms': speed[low],
        'max_speed_after_min': max(speed[low:]),
    }
