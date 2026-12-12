"""손으로 계산한 UR5e 정기구학(DH)을 robot_state_publisher의 TF와 비교한다.

ur_model.launch.py를 먼저 띄운 상태에서 실행한다. 이 노드가 /joint_states를 직접 발행하고,
TF에서 base → tool0 변환을 읽어 DH 계산값과의 차이를 출력한다.
"""
import math
import sys

from kinematics_basics import rotations as rot
from kinematics_basics import ur_kinematics as ur
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener


class FkVsTf(Node):
    def __init__(self):
        super().__init__('fk_vs_tf')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def publish(self, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ur.JOINT_NAMES
        msg.position = [float(a) for a in q]
        self.pub.publish(msg)
        return Time.from_msg(msg.header.stamp)

    def tf_pose(self, q, parent='base', timeout=3.0):
        """q를 발행하고, 그 시각 이후에 나온 parent → tool0 변환을 기다려 4×4 행렬로 돌려준다."""
        end = self.get_clock().now() + Duration(seconds=timeout)
        while self.get_clock().now() < end:
            stamp = self.publish(q)
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                tf = self.buffer.lookup_transform(parent, 'tool0', Time())
            except Exception:     # 아직 TF가 없으면 다시 시도
                continue
            if Time.from_msg(tf.header.stamp) >= stamp:
                t = np.eye(4)
                tr, r = tf.transform.translation, tf.transform.rotation
                t[:3, :3] = rot.quat_to_matrix((r.x, r.y, r.z, r.w))
                t[:3, 3] = (tr.x, tr.y, tr.z)
                return t
        return None


def main():
    rclpy.init()
    node = FkVsTf()
    rng = np.random.default_rng(7)
    configs = [[0.0] * 6, [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]]
    configs += [list(rng.uniform(-math.pi, math.pi, 6)) for _ in range(8)]
    worst_pos = worst_rot = 0.0
    for i, q in enumerate(configs):
        t_tf = node.tf_pose(q)
        if t_tf is None:
            print('TF를 받지 못했습니다. ur_model.launch.py가 떠 있는지 확인하세요.')
            sys.exit(1)
        t_dh = ur.forward(q)
        d_pos = np.linalg.norm(t_tf[:3, 3] - t_dh[:3, 3])
        d_rot = np.linalg.norm(ur.rotation_error(t_tf[:3, :3], t_dh[:3, :3]))
        worst_pos, worst_rot = max(worst_pos, d_pos), max(worst_rot, d_rot)
        print(f'{i:2d} tool0 = {np.round(t_dh[:3, 3], 4)}  '
              f'위치 차 {d_pos:.1e} m, 자세 차 {d_rot:.1e} rad')
    print(f'최대 차이: 위치 {worst_pos:.1e} m, 자세 {worst_rot:.1e} rad')
    # base_link는 base를 z축으로 180° 돌린 프레임이다(UR 제어기 좌표와 ROS 관례의 차이)
    t_link = node.tf_pose(configs[0], parent='base_link')
    print('base_link에서 본 tool0 (모든 관절 0):', np.round(t_link[:3, 3], 4))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
