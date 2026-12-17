"""
39장: 검증기와 안전 정지 노드가 함께 보는 작업 장면과 한계값 (base_link 기준, m).

값은 이 실습 장면을 위한 예시다. 실제 셀에서는 위험성 평가로 정한다.
"""
FLOOR_Z = 0.0                    # 로봇이 놓인 작업대 윗면
KEEP_OUT = {                     # 들어가면 안 되는 상자: (x 범위, y 범위, z 범위)
    'parts_bin': ((0.30, 0.60), (-0.60, -0.30), (0.0, 0.45)),
}
MAX_REACH = 0.85                 # 공구 끝(tool0)의 수평 거리 상한

# 계획 검증(39-2): 여유를 두고 거른다
PLAN_MIN_Z = 0.05                # 팔의 모든 점이 작업대 위 5 cm 이상
PLAN_BOX_MARGIN = 0.05           # 금지 상자를 사방 5 cm 키워서 본다
PLAN_TCP_SPEED = 0.5             # m/s. 공구 끝 속도 상한

# 독립 안전 정지(39-3): 계획 검증보다 느슨하게. 정상 계획은 절대 걸리지 않아야 한다
STOP_MIN_Z = 0.03
STOP_JOINT_SPEED = 1.3           # rad/s (계획 상한 1.0의 1.3배)
STOP_TCP_SPEED = 0.7             # m/s
HEARTBEAT_TIMEOUT = 0.5          # s. 실행기 신호가 이보다 오래 없는데 팔이 움직이면 정지


def in_box(p, box, margin=0.0):
    return all(lo - margin <= c <= hi + margin for c, (lo, hi) in zip(p, box))
