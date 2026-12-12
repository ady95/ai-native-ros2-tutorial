"""tf2 Buffer를 노드 없이 직접 채워 TF 트리의 성질을 확인한다."""
import pytest
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, ExtrapolationException, LookupException


def make_tf(parent, child, x, y, z, sec):
    t = TransformStamped()
    t.header.frame_id = parent
    t.header.stamp = TimeMsg(sec=sec)
    t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.w = 1.0
    return t


@pytest.fixture
def buf():
    b = Buffer()
    # TurtleBot3와 같은 꼴의 트리: odom → base_footprint → base_link → base_scan
    for sec in (10, 11):  # 동적 변환은 10 s, 11 s 두 번 들어옴 (로봇이 0.2 m 전진)
        b.set_transform(make_tf('odom', 'base_footprint', 0.2 * (sec - 10), 0, 0, sec), 'test')
    b.set_transform_static(make_tf('base_footprint', 'base_link', 0, 0, 0.010, 0), 'test')
    b.set_transform_static(make_tf('base_link', 'base_scan', -0.064, 0, 0.122, 0), 'test')
    return b


def test_chain_adds_up(buf):
    tf = buf.lookup_transform('odom', 'base_scan', Time())  # 가장 최근(11 s)
    p = tf.transform.translation
    assert (p.x, p.y, p.z) == pytest.approx((0.2 - 0.064, 0.0, 0.132))


def test_interpolation_between_stamps(buf):
    tf = buf.lookup_transform('odom', 'base_footprint', Time(seconds=10, nanoseconds=500_000_000))
    assert tf.transform.translation.x == pytest.approx(0.1)


def test_future_time_is_extrapolation(buf):
    with pytest.raises(ExtrapolationException):
        buf.lookup_transform('odom', 'base_footprint', Time(seconds=12), Duration())


def test_unknown_frame(buf):
    with pytest.raises(LookupException):
        buf.lookup_transform('map', 'base_link', Time())
