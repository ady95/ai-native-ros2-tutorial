#!/usr/bin/env python3
"""41-2: MCAP 파일을 ROS 없이 읽어, 다른 도구(Foxglove 등)가 해석할 수 있는지 미리 본다.

토픽마다 메시지 정의(schema) 크기와 첫 메시지 해석 결과를 출력한다.
정의가 비어 있으면 ROS가 설치되지 않은 도구는 그 토픽을 해석하지 못한다.
필요: pip install mcap mcap-ros2-support
사용: python3 mcap_check.py <파일.mcap>
"""
import sys

from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory


def main():
    path = sys.argv[1]
    with open(path, 'rb') as f:
        reader = make_reader(f)
        summary = reader.get_summary()
        header = reader.get_header()
        chunk_comp = sorted({c.compression or 'none' for c in summary.chunk_indexes})
    print(f'profile={header.profile} library={header.library} chunk_compression={chunk_comp}')
    for ch in sorted(summary.channels.values(), key=lambda c: c.topic):
        schema = summary.schemas.get(ch.schema_id)
        size = len(schema.data) if schema else 0
        with open(path, 'rb') as f:
            reader = make_reader(f, decoder_factories=[DecoderFactory()])
            try:
                result = 'no message'
                for _, _, _, msg in reader.iter_decoded_messages(topics=[ch.topic]):
                    result = 'OK'
                    break
            except Exception as e:  # 정의가 없거나 해석 불가
                result = f'FAIL {type(e).__name__}'
        print(f'  {ch.topic:42s} {schema.name if schema else "-":45s} 정의 {size:6d} B  {result}')


if __name__ == '__main__':
    main()
