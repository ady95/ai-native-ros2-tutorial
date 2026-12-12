"""인식 결과 메시지 변환을 확인한다(ultralytics 없이)."""
import numpy as np
from std_msgs.msg import Header

from vision_basics.detections import make_array, make_detection
from vision_basics.yolo_detector import boxes_to_detections


def test_make_detection_fields():
    h = Header(frame_id='camera_optical_frame')
    d = make_detection(h, 'red', 0.9, 10.0, 20.0, 4.0, 6.0)
    assert d.header.frame_id == 'camera_optical_frame'
    assert d.results[0].hypothesis.class_id == 'red'
    assert d.results[0].hypothesis.score == 0.9
    assert (d.bbox.center.position.x, d.bbox.center.position.y) == (10.0, 20.0)
    assert (d.bbox.size_x, d.bbox.size_y) == (4.0, 6.0)


def test_boxes_to_detections_uses_class_names():
    names = {0: 'person', 56: 'chair'}
    xywh = np.array([[100.0, 50.0, 20.0, 60.0], [300.0, 200.0, 40.0, 40.0]])
    dets = boxes_to_detections(Header(), names, xywh, np.array([0.8, 0.5]), np.array([0.0, 56.0]))
    assert [d.id for d in dets] == ['person', 'chair']
    arr = make_array(Header(frame_id='cam'), dets)
    assert arr.header.frame_id == 'cam' and len(arr.detections) == 2
