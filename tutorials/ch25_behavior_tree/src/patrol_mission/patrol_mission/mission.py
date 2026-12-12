"""순찰 임무의 결정 규칙. Nav2 없이 테스트할 수 있게 분리했다."""
import yaml


def load_route(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    for key in ('home', 'waypoints'):
        if key not in data:
            raise ValueError(f'{path}에 {key}가 없습니다')
    for i, w in enumerate(data['waypoints']):
        w.setdefault('name', f'wp{i}')
        w.setdefault('yaw', 0.0)
    data['home'].setdefault('yaw', 0.0)
    return data['home'], data['waypoints']


class Mission:
    """몇 바퀴를 돌지, 실패가 이어지면 언제 그만둘지 정한다.

    - 한 지점에 실패하면 기록하고 다음 지점으로 간다(건너뛰기)
    - 실패가 max_consecutive_failures번 이어지면 순찰을 멈추고 home으로 돌아간다
    """

    def __init__(self, waypoints, rounds, max_consecutive_failures=2):
        self.waypoints = waypoints
        self.rounds = rounds
        self.max_fail = max_consecutive_failures
        self.round = 0
        self.index = 0
        self.consecutive_failures = 0
        self.aborted = False

    def next_target(self):
        """다음에 갈 지점. 끝났으면 None."""
        if self.aborted or self.round >= self.rounds:
            return None
        return self.waypoints[self.index]

    def report(self, succeeded):
        self.consecutive_failures = 0 if succeeded else self.consecutive_failures + 1
        if self.consecutive_failures >= self.max_fail:
            self.aborted = True
            return
        self.index += 1
        if self.index == len(self.waypoints):
            self.index = 0
            self.round += 1
