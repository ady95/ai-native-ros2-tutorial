"""ROS와 무관한 순수 함수. 단위 테스트 대상."""


def format_beat(robot_name, message, count):
    """하트비트 메시지 문자열을 만든다."""
    return f'{robot_name}: {message} #{count}'


def is_stale(last_stamp, now, timeout_s):
    """마지막 수신 시각에서 timeout_s가 지났으면 True. 한 번도 못 받았으면 True."""
    if last_stamp is None:
        return True
    return (now - last_stamp) > timeout_s


def check_message(value):
    """파라미터 message를 검사해 (성공 여부, 이유)를 돌려준다."""
    if not isinstance(value, str) or not value.strip():
        return False, 'message는 빈 문자열일 수 없습니다'
    if len(value) > 64:
        return False, 'message는 64자 이하여야 합니다'
    return True, ''
