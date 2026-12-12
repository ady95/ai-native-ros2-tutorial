"""상태 판정 로직(ROS와 무관)."""
from collections import deque

ORDER = {'CRITICAL': 0, 'LOW': 1, 'OK': 2}


def classify(v, low, critical):
    """히스테리시스 없이 전압만으로 정한 상태."""
    if v < critical:
        return 'CRITICAL'
    if v < low:
        return 'LOW'
    return 'OK'


def next_state(state, v, low, critical, hysteresis):
    """현재 상태와 평균 전압으로 다음 상태를 정한다."""
    raw = classify(v, low, critical)
    if state is None or ORDER[raw] <= ORDER[state]:
        return raw                      # 첫 판정이거나 나빠지는(같은) 쪽은 바로
    # 좋아지는 쪽은 여유(hysteresis)를 넘어야 바뀐다
    if state == 'CRITICAL' and v < critical + hysteresis:
        return 'CRITICAL'
    if v >= low + hysteresis:
        return 'OK'
    return 'LOW'


class MovingAverage:
    """최근 n개 샘플의 평균."""

    def __init__(self, n):
        self.buf = deque(maxlen=n)

    def resize(self, n):
        self.buf = deque(self.buf, maxlen=n)

    def add(self, x):
        self.buf.append(x)
        return sum(self.buf) / len(self.buf)

    def clear(self):
        self.buf.clear()
