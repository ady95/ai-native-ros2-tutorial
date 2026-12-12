"""서비스가 쓰는 계산 — ROS 2와 분리한 순수 함수."""


def compute_stats(values):
    """(성공 여부, 메시지, 평균, 최솟값, 최댓값)을 돌려준다."""
    if not values:
        return False, 'values is empty', 0.0, 0.0, 0.0
    return True, 'ok', sum(values) / len(values), min(values), max(values)
