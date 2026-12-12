"""rgb8 영상을 OpenCV(BGR)로 바꿀 때 색 순서를 확인한다(30-1의 함정)."""
from cv_bridge import CvBridge
import numpy as np

from vision_basics.color import DEFAULT_HSV, detect_color


def rgb8_red_message():
    """빨간 사각형이 있는 rgb8 Image 메시지(Gazebo 카메라와 같은 인코딩)."""
    rgb = np.full((120, 160, 3), 128, np.uint8)
    rgb[40:80, 60:100] = (200, 0, 0)  # RGB 순서로 빨강
    return CvBridge().cv2_to_imgmsg(rgb, encoding='rgb8')


def test_bgr8_conversion_keeps_red():
    img = CvBridge().imgmsg_to_cv2(rgb8_red_message(), desired_encoding='bgr8')
    assert len(detect_color(img, DEFAULT_HSV['red'])) == 1


def test_passthrough_swaps_red_and_blue():
    img = CvBridge().imgmsg_to_cv2(rgb8_red_message(), desired_encoding='passthrough')
    # 변환 없이 OpenCV에 넘기면 빨강이 파랑으로 보인다
    assert detect_color(img, DEFAULT_HSV['red']) == []
    assert len(detect_color(img, DEFAULT_HSV['blue'])) == 1
