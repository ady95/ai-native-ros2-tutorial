"""파라미터 문자열로 QoS 프로필을 만들고, 두 프로필이 연결될 수 있는지 판정한다."""
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

RELIABILITY = {
    'reliable': ReliabilityPolicy.RELIABLE,
    'best_effort': ReliabilityPolicy.BEST_EFFORT,
}
DURABILITY = {
    'volatile': DurabilityPolicy.VOLATILE,
    'transient_local': DurabilityPolicy.TRANSIENT_LOCAL,
}


def make_qos(reliability='reliable', durability='volatile', depth=10):
    """문자열 설정으로 QoSProfile을 만든다. 모르는 값이면 ValueError."""
    if reliability not in RELIABILITY:
        raise ValueError(f'reliability는 {list(RELIABILITY)} 중 하나: {reliability}')
    if durability not in DURABILITY:
        raise ValueError(f'durability는 {list(DURABILITY)} 중 하나: {durability}')
    return QoSProfile(depth=depth, reliability=RELIABILITY[reliability],
                      durability=DURABILITY[durability])


def compatible(pub, sub):
    """발행자가 구독자의 요구를 만족하는지 본다. (연결 여부, 맞지 않는 정책 이름)."""
    if (pub.reliability == ReliabilityPolicy.BEST_EFFORT
            and sub.reliability == ReliabilityPolicy.RELIABLE):
        return False, 'RELIABILITY'
    if (pub.durability == DurabilityPolicy.VOLATILE
            and sub.durability == DurabilityPolicy.TRANSIENT_LOCAL):
        return False, 'DURABILITY'
    return True, ''
