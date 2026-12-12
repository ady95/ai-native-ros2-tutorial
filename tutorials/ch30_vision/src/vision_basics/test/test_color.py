"""색 분할 함수를 합성 영상으로 확인한다."""
import cv2
import numpy as np

from vision_basics.color import DEFAULT_HSV, detect_color


def scene():
    """회색 바탕에 빨강(큰 것)·빨강(작은 것)·초록 사각형을 그린 BGR 영상."""
    img = np.full((240, 320, 3), 128, np.uint8)
    cv2.rectangle(img, (20, 30), (79, 89), (0, 0, 200), -1)      # 빨강 60×60
    cv2.rectangle(img, (200, 150), (219, 169), (0, 0, 200), -1)  # 빨강 20×20
    cv2.rectangle(img, (120, 100), (159, 139), (0, 180, 0), -1)  # 초록 40×40
    return img


def test_red_wraps_hue_and_sorted_by_area():
    blobs = detect_color(scene(), DEFAULT_HSV['red'], min_area=100)
    assert len(blobs) == 2
    assert blobs[0]['area'] > blobs[1]['area']
    assert abs(blobs[0]['cx'] - 49.5) < 1.0 and abs(blobs[0]['cy'] - 59.5) < 1.0


def test_green_center():
    blobs = detect_color(scene(), DEFAULT_HSV['green'])
    assert len(blobs) == 1
    assert abs(blobs[0]['cx'] - 139.5) < 1.0 and abs(blobs[0]['cy'] - 119.5) < 1.0
    assert (blobs[0]['w'], blobs[0]['h']) == (40, 40)


def test_min_area_filters_small_blob():
    blobs = detect_color(scene(), DEFAULT_HSV['red'], min_area=1000)
    assert len(blobs) == 1


def test_gray_background_not_detected():
    img = np.full((240, 320, 3), 128, np.uint8)
    for rng in DEFAULT_HSV.values():
        assert detect_color(img, rng) == []
