#!/usr/bin/env python3
"""record_demos.py의 에피소드(npz)를 LeRobot 데이터셋으로 바꾼다. lerobot이 설치된 환경에서 실행한다.

action = 다음 프레임의 관절값 6개 + 다음 프레임의 흡착 명령(0/1). 성공한 에피소드만 쓴다.
사용법: python to_lerobot.py <npz 폴더> <데이터셋 폴더>
"""
import glob
import os
import sys

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

NAMES = ['shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3', 'suction']
IMG = {'dtype': 'image', 'shape': (256, 256, 3), 'names': ['height', 'width', 'channels']}
FEATURES = {
    'observation.images.camera1': IMG,          # 천장 카메라
    'observation.images.camera2': IMG,          # 손목 카메라
    'observation.state': {'dtype': 'float32', 'shape': (7,), 'names': NAMES},
    'action': {'dtype': 'float32', 'shape': (7,), 'names': NAMES},
}


def main():
    src, dst = sys.argv[1], sys.argv[2]
    ds = LeRobotDataset.create('local/pp45', fps=10, features=FEATURES, root=dst,
                               robot_type='ur5e_suction', use_videos=False)
    used = frames = 0
    for path in sorted(glob.glob(os.path.join(src, 'ep_*.npz'))):
        ep = np.load(path)
        if not bool(ep['success']):
            continue
        st = ep['state']
        act = np.concatenate([st[1:], st[-1:]])      # 다음 프레임 값(마지막은 그대로)
        for t in range(len(st)):
            ds.add_frame({'observation.images.camera1': ep['overhead'][t],
                          'observation.images.camera2': ep['wrist'][t],
                          'observation.state': st[t], 'action': act[t],
                          'task': str(ep['task'])})
        ds.save_episode()
        used += 1
        frames += len(st)
    ds.finalize()
    print(f'episodes {used}, frames {frames}')


if __name__ == '__main__':
    main()
