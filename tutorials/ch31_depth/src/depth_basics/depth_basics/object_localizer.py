"""
2D 인식 결과 + 깊이 영상 → 물체의 3D 위치. 결과를 TF 좌표계와 Detection3DArray로 발행한다.

검출기(색 분할이든 YOLO든)는 Detection2DArray만 내면 된다. 이 노드는 그 상자 가운데의
깊이를 읽어 광학 좌표계 3D 점을 만들고, TF로 target_frame(기본 world) 좌표로 바꾼다.

ros2 run depth_basics object_localizer --ros-args -p target_frame:=world -p object_radius:=0.05
"""
from collections import OrderedDict

from cv_bridge import CvBridge
from depth_basics.geometry import apply_transform, deproject, push_along_ray, robust_depth
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from vision_msgs.msg import Detection2DArray, Detection3D, Detection3DArray


def stamp_key(stamp):
    """header.stamp를 사전 키로 쓸 정수(나노초)로 바꾼다."""
    return stamp.sec * 10**9 + stamp.nanosec


class ObjectLocalizer(Node):
    """인식 결과마다 3D 위치를 구해 object_<라벨> 좌표계로 방송한다."""

    def __init__(self):
        super().__init__('object_localizer')
        self.target_frame = self.declare_parameter('target_frame', 'world').value
        # 깊이는 물체 '표면'까지의 거리다. 물체 중심을 원하면 광선 방향으로 이만큼 더 들어간다
        self.object_radius = self.declare_parameter('object_radius', 0.0).value
        self.frame_prefix = self.declare_parameter('frame_prefix', 'object_').value
        self.max_stamp_diff = self.declare_parameter('max_stamp_diff', 0.05).value

        self.bridge = CvBridge()
        self.info = None
        self.depths = OrderedDict()          # stamp(ns) → 깊이 영상(numpy)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.pub = self.create_publisher(Detection3DArray, 'objects', 10)

        self.create_subscription(CameraInfo, 'camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(Image, 'depth_image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, 'detections', self.on_detections, 10)

    def on_depth(self, msg):
        """최근 깊이 영상 몇 장을 시각별로 보관한다(인식 결과와 짝을 맞추기 위해)."""
        self.depths[stamp_key(msg.header.stamp)] = (
            self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough'))
        while len(self.depths) > 10:
            self.depths.popitem(last=False)

    def matching_depth(self, stamp):
        """인식 결과와 시각이 가장 가까운 깊이 영상. 차이가 max_stamp_diff보다 크면 None."""
        if not self.depths:
            return None
        key = stamp_key(stamp)
        best = min(self.depths, key=lambda k: abs(k - key))
        return self.depths[best] if abs(best - key) <= self.max_stamp_diff * 1e9 else None

    def on_detections(self, msg):
        """인식 결과 한 묶음을 3D로 바꿔 TF와 토픽으로 발행한다."""
        depth = self.matching_depth(msg.header.stamp)
        if self.info is None or depth is None:
            return
        try:
            # 영상이 찍힌 시각의 카메라 자세를 쓴다(카메라가 움직이는 로봇에 달려 있어도 맞도록)
            tf = self.tf_buffer.lookup_transform(self.target_frame, msg.header.frame_id,
                                                 Time.from_msg(msg.header.stamp),
                                                 timeout=Duration(seconds=0.1))
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'TF 조회 실패: {e}', throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.target_frame
        seen = {}
        for det in msg.detections:
            b = det.bbox
            u, v = b.center.position.x, b.center.position.y
            z = robust_depth(depth, u, v, b.size_x, b.size_y)
            if z is None:
                continue
            p_cam = deproject(u, v, z, self.info.k)
            if self.object_radius > 0:
                p_cam = push_along_ray(p_cam, self.object_radius)
            p = apply_transform((t.x, t.y, t.z), (q.x, q.y, q.z, q.w), p_cam)

            label = det.results[0].hypothesis.class_id if det.results else det.id
            n = seen.get(label, 0)
            seen[label] = n + 1
            child = f'{self.frame_prefix}{label}' + (f'_{n}' if n else '')
            self.send_tf(msg.header.stamp, child, p)

            d3 = Detection3D()
            d3.header = out.header
            d3.id = child
            d3.results = det.results
            d3.bbox.center.position.x, d3.bbox.center.position.y, d3.bbox.center.position.z = p
            d3.bbox.center.orientation.w = 1.0
            out.detections.append(d3)
        self.pub.publish(out)

    def send_tf(self, stamp, child, p):
        """target_frame → child 변환을 방송한다(회전은 없음: 위치만 알기 때문)."""
        ts = TransformStamped()
        ts.header.stamp = stamp
        ts.header.frame_id = self.target_frame
        ts.child_frame_id = child
        ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z = p
        ts.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(ts)


def main():
    """노드를 실행한다."""
    rclpy.init()
    node = ObjectLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
