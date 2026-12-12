#!/usr/bin/env python3
"""29-4: 01_common_robots/ur/pick_place의 점검을 그대로 쓰되, 고장을 하나 넣어 실행한다.

  --fault none        정상 실행
  --fault no_suction  흡착(붙이기) 명령을 보내지 않는다. 팔의 동작은 모두 성공한다
  --fault offset      놓을 위치를 y로 3 cm 잘못 안다(0.25 → 0.28). 점검 코드도 같은 값을 기준으로 쓴다

출력(JSON)에는 로봇 쪽 판단(모든 단계 성공 여부)과, 같은 코드 안의 점검 결과(success)가 함께 들어간다.
독립 관찰은 gz_observer.py가 따로 한다.

사전 실행: ros2 launch <실습 저장소>/tutorials/01_common_robots/ur/pick_place/pick_place.launch.py
사용법:   python3 fault_run.py --fault no_suction
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '01_common_robots', 'ur', 'pick_place'))

import pick_place_check as ppc  # noqa: E402
import rclpy  # noqa: E402

TRUE_PLACE = (0.45, 0.25)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--fault', choices=['none', 'no_suction', 'offset'], default='none')
    args = parser.parse_args()

    place = (0.45, 0.28) if args.fault == 'offset' else TRUE_PLACE
    if args.fault == 'no_suction':
        # 붙이기(on=True)만 건너뛴다. DetachableJoint는 시작할 때 이미 붙어 있으므로
        # wait_ready()의 첫 해제(on=False)까지 막으면 팔이 상자를 끌고 다닌다
        original = ppc.PickPlace.suction
        ppc.PickPlace.suction = lambda self, on: self.settle(0.5) if on else original(self, on)

    rclpy.init()
    n = ppc.PickPlace()
    out = {'fault': args.fault, 'place_target_used': list(place)}
    t0 = time.monotonic()
    ppc.wait_ready(n, out)
    out['box_at_start'] = n.box_state()
    start_xy = out['box_at_start']['xyz'][:2]
    ppc.setup_scene(n, out, start_xy)
    ppc.pick_and_place(n, out, start_xy, place)
    out['robot_steps_ok'] = all(s['success'] for s in out['steps'])
    out['total_wall_s'] = round(time.monotonic() - t0, 1)
    print(json.dumps(out, indent=2, ensure_ascii=False))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
