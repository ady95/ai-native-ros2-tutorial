"""
깊이 영상·포인트 클라우드의 구성을 출력하고, 같은 픽셀을 두 방법으로 3D로 바꿔 비교한다.

ros2 run depth_basics depth_probe --ros-args -p u:=320 -p v:=300
"""
import math

from cv_bridge import CvBridge
from depth_basics.geometry import deproject
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2


class DepthProbe(Node):
    """깊이 영상, camera_info, 포인트 클라우드를 한 장씩 받아 요약하고 끝낸다."""

    def __init__(self):
        super().__init__('depth_probe')
        self.u = self.declare_parameter('u', 320).value
        self.v = self.declare_parameter('v', 240).value
        prefix = self.declare_parameter('prefix', '/rgbd_camera').value
        self.bridge = CvBridge()
        self.depth = self.info = self.cloud = None
        self.create_subscription(Image, f'{prefix}/depth_image',
                                 lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, f'{prefix}/camera_info',
                                 lambda m: setattr(self, 'info', m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, f'{prefix}/points',
                                 lambda m: setattr(self, 'cloud', m), qos_profile_sensor_data)

    def ready(self):
        """세 메시지를 모두 받았는지."""
        return None not in (self.depth, self.info, self.cloud)

    def report(self):
        """받은 메시지를 요약하고, 지정 픽셀의 3D 점을 두 방법으로 구해 비교한다."""
        log = self.get_logger().info
        d = self.bridge.imgmsg_to_cv2(self.depth, desired_encoding='passthrough')
        finite = np.isfinite(d)
        log(f'[깊이 영상] frame_id={self.depth.header.frame_id} encoding={self.depth.encoding} '
            f'{self.depth.width}x{self.depth.height} dtype={d.dtype}')
        log(f'  유효 {int(finite.sum())} / 전체 {d.size} 픽셀, '
            f'범위 {float(d[finite].min()):.3f}~{float(d[finite].max()):.3f} m, '
            f'왼쪽 위 픽셀 {float(d[0, 0]):.3f} m')
        c = self.cloud
        log(f'[포인트 클라우드] frame_id={c.header.frame_id} width={c.width} height={c.height} '
            f'point_step={c.point_step} is_dense={c.is_dense}')
        log('  fields=' + ', '.join(f'{f.name}(off {f.offset})' for f in c.fields))

        u, v = self.u, self.v
        z = float(d[v, u])
        mine = deproject(u, v, z, self.info.k)
        log(f'[픽셀 ({u}, {v})] 깊이 z={z:.4f} m → 직접 계산(광학 좌표계) '
            f'x={mine[0]:.4f} y={mine[1]:.4f} z={mine[2]:.4f}')
        # 정렬된(organized) 클라우드: 픽셀 (u, v)의 점은 v * width + u 번째
        pts = point_cloud2.read_points_numpy(c, field_names=('x', 'y', 'z'), skip_nans=False)
        p = pts[v * c.width + u]
        log(f'  클라우드의 같은 점: x={p[0]:.4f} y={p[1]:.4f} z={p[2]:.4f} '
            f'(거리 {math.dist((0, 0, 0), p):.4f} m)')


def main():
    """세 메시지를 받으면 요약을 출력하고 끝낸다."""
    rclpy.init()
    node = DepthProbe()
    try:
        while rclpy.ok() and not node.ready():
            rclpy.spin_once(node, timeout_sec=0.1)
        node.report()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
