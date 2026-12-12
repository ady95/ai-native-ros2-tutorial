OK = 'OK'
LOW = 'LOW'
CRITICAL = 'CRITICAL'


def judge_state(prev, v, low, critical, hysteresis):
    """Return the next state for average voltage v given previous state (or None)."""
    if prev is None:
        if v < critical:
            return CRITICAL
        if v < low:
            return LOW
        return OK
    if prev == OK:
        if v < critical:
            return CRITICAL
        if v < low:
            return LOW
        return OK
    if prev == LOW:
        if v < critical:
            return CRITICAL
        if v >= low + hysteresis:
            return OK
        return LOW
    # prev == CRITICAL
    if v >= critical + hysteresis:
        return OK if v >= low + hysteresis else LOW
    return CRITICAL
