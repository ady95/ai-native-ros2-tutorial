"""HSV 색 분할: ROS에 의존하지 않는 순수 함수(단위 테스트 대상)."""
import cv2
import numpy as np

# 색 이름별 HSV 범위 [H하한, S하한, V하한, H상한, S상한, V상한].
# OpenCV의 H는 0~179. 빨강은 0 근처와 179 근처에 걸쳐 있어 하한 > 상한으로 적는다.
DEFAULT_HSV = {
    'red': [170, 120, 60, 10, 255, 255],
    'green': [45, 120, 60, 75, 255, 255],
    'blue': [105, 120, 60, 130, 255, 255],
}


def color_mask(bgr, hsv_range):
    """BGR 영상에서 hsv_range에 드는 픽셀을 255로 표시한 마스크를 돌려준다."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h_lo, s_lo, v_lo, h_hi, s_hi, v_hi = hsv_range
    if h_lo <= h_hi:
        return cv2.inRange(hsv, (h_lo, s_lo, v_lo), (h_hi, s_hi, v_hi))
    # 색상(H)이 179를 넘어 0으로 이어지는 경우(빨강): 두 구간을 합친다
    return (cv2.inRange(hsv, (0, s_lo, v_lo), (h_hi, s_hi, v_hi))
            | cv2.inRange(hsv, (h_lo, s_lo, v_lo), (179, s_hi, v_hi)))


def detect_color(bgr, hsv_range, min_area=100):
    """
    색 덩어리를 찾아 큰 것부터 돌려준다.

    각 항목: cx, cy(무게중심 픽셀), x, y, w, h(외접 사각형), area(픽셀 수)
    """
    mask = color_mask(bgr, hsv_range)
    # 작은 잡음 제거(열림 연산)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blobs = []
    for c in contours:
        m = cv2.moments(c)
        if m['m00'] < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        blobs.append({'cx': m['m10'] / m['m00'], 'cy': m['m01'] / m['m00'],
                      'x': x, 'y': y, 'w': w, 'h': h, 'area': float(m['m00'])})
    return sorted(blobs, key=lambda b: b['area'], reverse=True)
