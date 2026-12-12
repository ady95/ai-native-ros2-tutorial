"""차동 구동(differential drive) 기구학과 오도메트리."""
import math


def wheels_to_body(w_left, w_right, radius, separation):
    """바퀴 각속도(rad/s) → 로봇 선속도 v(m/s), 각속도 w(rad/s)."""
    v_l, v_r = w_left * radius, w_right * radius
    return (v_r + v_l) / 2, (v_r - v_l) / separation


def body_to_wheels(v, w, radius, separation):
    """로봇 속도 → 바퀴 각속도. 제어기가 cmd_vel을 받아 하는 일이다."""
    v_l = v - w * separation / 2
    v_r = v + w * separation / 2
    return v_l / radius, v_r / radius


class WheelOdometry:
    """바퀴 회전각(joint_states의 position)이 바뀐 만큼 자세를 적분한다."""

    def __init__(self, radius, separation):
        self.radius = radius
        self.separation = separation
        self.x = self.y = self.theta = 0.0
        self._last = None

    def update(self, pos_left, pos_right):
        if self._last is None:
            self._last = (pos_left, pos_right)
            return
        d_l = (pos_left - self._last[0]) * self.radius     # 왼바퀴가 굴러간 거리
        d_r = (pos_right - self._last[1]) * self.radius
        self._last = (pos_left, pos_right)
        ds = (d_r + d_l) / 2
        dth = (d_r - d_l) / self.separation
        # 구간 중간 방향으로 전진했다고 본다(2차 룽게-쿠타)
        self.x += ds * math.cos(self.theta + dth / 2)
        self.y += ds * math.sin(self.theta + dth / 2)
        self.theta = math.atan2(math.sin(self.theta + dth), math.cos(self.theta + dth))

    def pose(self):
        return self.x, self.y, self.theta


def arc_pose(v, w, t):
    """일정한 v, w로 t초 달렸을 때의 이론 위치(출발점 원점, 방향 +x)."""
    if abs(w) < 1e-12:
        return v * t, 0.0, 0.0
    th = w * t
    return v / w * math.sin(th), v / w * (1 - math.cos(th)), math.atan2(math.sin(th), math.cos(th))
