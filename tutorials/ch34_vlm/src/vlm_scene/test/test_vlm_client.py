"""VLM 답 해석 함수 시험: 서버 없이 모델이 실제로 돌려준 형태의 문자열로 확인한다."""
import numpy as np
import pytest
from vlm_scene.vlm_client import boxes_to_pixels, build_request, encode_image, parse_json


def test_parse_json_with_fence():
    """qwen3.5가 실제로 돌려준 형태: 코드 펜스 안의 목록."""
    text = '```json\n[{"bbox_2d": [713, 81, 809, 514], "label": "person"}]\n```'
    assert parse_json(text)[0]['label'] == 'person'


def test_parse_json_with_preamble():
    """앞에 설명이 붙어도 첫 JSON을 꺼낸다."""
    assert parse_json('Here you go: {"objects": []} done') == {'objects': []}


def test_parse_json_fails_loudly():
    """JSON이 없으면 조용히 빈 값을 주지 않고 예외를 낸다."""
    with pytest.raises(ValueError):
        parse_json('I see a chair.')


def test_boxes_to_pixels_scale():
    """0~1000 정규화 좌표를 640×480 픽셀로 바꾼다."""
    (label, cx, cy, w, h), = boxes_to_pixels(
        [{'label': 'person', 'bbox_2d': [713, 81, 809, 514]}], 640, 480)
    assert label == 'person'
    assert cx == pytest.approx((713 + 809) / 2 * 0.64)
    assert h == pytest.approx((514 - 81) * 0.48)


def test_boxes_to_pixels_drops_bad_items():
    """좌표가 빠졌거나 넓이가 없는 항목은 버리고, 뒤집힌 좌표는 바로잡는다."""
    objs = [{'label': 'a'}, {'label': 'b', 'bbox_2d': [5, 5, 5, 5]},
            {'label': 'c', 'bbox_2d': [500, 500, 100, 100]}]
    out = boxes_to_pixels(objs, 1000, 1000)
    assert [o[0] for o in out] == ['c']
    assert out[0][3] == pytest.approx(400)


def test_build_request_has_image_then_text():
    """요청 본문: 이미지 다음에 질문. 추가 필드(extra)가 합쳐진다."""
    url = encode_image(np.zeros((4, 4, 3), np.uint8))
    assert url.startswith('data:image/jpeg;base64,')
    body = build_request('m', 'q?', url, extra={'reasoning_effort': 'none'})
    parts = body['messages'][-1]['content']
    assert [p['type'] for p in parts] == ['image_url', 'text']
    assert body['reasoning_effort'] == 'none'
