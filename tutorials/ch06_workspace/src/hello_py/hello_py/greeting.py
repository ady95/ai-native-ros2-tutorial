"""인사말을 만드는 순수 함수 — ROS 2 없이 단위 테스트할 수 있게 노드와 분리한다."""


def make_greeting(name: str, count: int) -> str:
    """이름과 횟수로 인사말을 만든다."""
    name = name.strip()
    if not name:
        raise ValueError('name must not be empty')
    if count < 1:
        raise ValueError('count must be >= 1')
    return f'Hello, {name}! ({count})'
