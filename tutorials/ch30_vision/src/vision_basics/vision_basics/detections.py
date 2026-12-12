"""인식 결과를 vision_msgs/Detection2D 메시지로 만드는 도우미."""
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


def make_detection(header, label, score, cx, cy, w, h):
    """중심 (cx, cy), 크기 (w, h) 픽셀 상자 하나를 Detection2D로 만든다."""
    d = Detection2D()
    d.header = header
    d.id = label
    d.bbox.center.position.x = float(cx)
    d.bbox.center.position.y = float(cy)
    d.bbox.size_x = float(w)
    d.bbox.size_y = float(h)
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id = label
    hyp.hypothesis.score = float(score)
    d.results.append(hyp)
    return d


def make_array(header, detections):
    """Detection2D 목록을 원본 영상과 같은 header를 가진 배열 메시지로 묶는다."""
    msg = Detection2DArray()
    msg.header = header
    msg.detections = list(detections)
    return msg
