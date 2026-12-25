#!/usr/bin/env python3
"""설치된 ur_controllers.yaml을 복사해 정지 시험용 설정을 만든다(표준 출력).

사용법: ./make_controllers.py <최대 감속도 rad/s^2, 0이면 끔> <Gazebo 위치 이득>
"""
import sys

from ament_index_python.packages import get_package_share_directory
import yaml

decel, gain = float(sys.argv[1]), float(sys.argv[2])
with open(get_package_share_directory('ur_simulation_gz') + '/config/ur_controllers.yaml') as f:
    cfg = yaml.safe_load(f)
jtc = cfg['joint_trajectory_controller']['ros__parameters']
jtc['state_publish_rate'] = 500.0                      # 정지 과정을 2 ms 간격으로 본다
if decel > 0.0:
    jtc['constraints']['decelerate_on_cancel'] = True
    for name in jtc['joints']:
        jtc['constraints'][name]['max_deceleration_on_cancel'] = decel
cfg['gz_ros_control'] = {'ros__parameters': {'position_proportional_gain': gain}}
print(yaml.safe_dump(cfg, sort_keys=False))
