"""계단 응답(step response) 지표 계산. 표본은 (시각 s, 값) 목록."""


def first_time_above(samples, threshold, after=0.0):
    """Return after 이후 처음으로 값이 threshold 이상이 된 시각. 없으면 None."""
    for t, v in samples:
        if t >= after and v >= threshold:
            return t
    return None


def first_time_below(samples, threshold, after=0.0):
    for t, v in samples:
        if t >= after and v <= threshold:
            return t
    return None


def mean_between(samples, t0, t1):
    vals = [v for t, v in samples if t0 <= t <= t1]
    return sum(vals) / len(vals) if vals else None


def step_metrics(samples, t_step, t_release, target):
    """명령을 t_step에 target으로 올리고, t_release에 끊었을 때의 지표."""
    t_move = first_time_above(samples, 0.05 * target, t_step)
    t_90 = first_time_above(samples, 0.9 * target, t_step)
    t_stop = first_time_below(samples, 0.05 * target, t_release)
    return {
        'dead_time_s': None if t_move is None else round(t_move - t_step, 3),
        'rise_to_90pct_s': None if t_90 is None else round(t_90 - t_step, 3),
        'steady_value': mean_between(samples, t_release - 1.0, t_release),
        'stop_after_release_s': None if t_stop is None else round(t_stop - t_release, 3),
    }
