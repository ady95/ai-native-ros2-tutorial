"""
픽셀과 3D 점 사이의 변환: ROS에 의존하지 않는 순수 함수(단위 테스트 대상).

광학 좌표계(optical frame) 관례: x 오른쪽, y 아래, z 앞(광축). REP 103.
"""
import math

import numpy as np


def deproject(u, v, depth, k):
    """
    픽셀 (u, v)와 깊이(광축 방향 거리 z, m)를 광학 좌표계 3D 점으로 바꾼다.

    k는 CameraInfo.k(3×3 내부 파라미터 행렬을 한 줄로 편 9개 값).
    x = (u - cx) * z / fx,  y = (v - cy) * z / fy
    """
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    return ((u - cx) * depth / fx, (v - cy) * depth / fy, float(depth))


def project(x, y, z, k):
    """광학 좌표계 점을 픽셀 (u, v)로 투영한다(deproject의 역)."""
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    return (fx * x / z + cx, fy * y / z + cy)


def push_along_ray(p, distance):
    """카메라에서 점 p 쪽으로 난 광선을 따라 distance만큼 더 들어간 점(표면 → 물체 안쪽)."""
    n = math.sqrt(p[0] ** 2 + p[1] ** 2 + p[2] ** 2)
    s = (n + distance) / n
    return (p[0] * s, p[1] * s, p[2] * s)


def robust_depth(depth_img, cx, cy, w, h, shrink=0.5):
    """
    상자 영역 가운데 부분(shrink 비율)의 유효 깊이 중앙값. 유효 값이 없으면 None.

    가장자리는 배경이 섞이기 쉬우므로 줄여서 쓴다. NaN·inf(측정 범위 밖)는 뺀다.
    """
    hh, ww = depth_img.shape[:2]
    x0 = int(max(0, cx - w * shrink / 2))
    x1 = int(min(ww, cx + w * shrink / 2 + 1))
    y0 = int(max(0, cy - h * shrink / 2))
    y1 = int(min(hh, cy + h * shrink / 2 + 1))
    patch = depth_img[y0:y1, x0:x1].astype(np.float64)
    vals = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(vals)) if vals.size else None


def quat_rotate(q, p):
    """쿼터니언 q = (x, y, z, w)로 점 p를 회전한다."""
    x, y, z, w = q
    r = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return tuple(float(c) for c in r @ np.asarray(p, dtype=np.float64))


def apply_transform(translation, rotation, p):
    """TF 변환(이동 translation, 회전 쿼터니언 rotation)을 점 p에 적용한다."""
    r = quat_rotate(rotation, p)
    return (r[0] + translation[0], r[1] + translation[1], r[2] + translation[2])
