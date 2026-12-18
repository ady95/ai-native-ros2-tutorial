#!/usr/bin/env python3
"""43-4: /diagnostics에서 상태가 바뀐 순간만 JSON Lines로 남긴다.

1초마다 오는 진단 메시지를 모두 저장하면 대부분 "OK, OK, OK"다.
항목별로 수준(OK/WARN/ERROR/STALE)이 바뀔 때만 한 줄을 쓴다. 운영 대시보드나 알림이 읽을 원자료다.

사용법: python3 diag_logger.py health.jsonl
"""
import json
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

LEVELS = {0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE'}


class DiagLogger(Node):
    def __init__(self, path):
        super().__init__('diag_logger')
        self.out = open(path, 'a', buffering=1)
        self.last = {}
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diag, 10)

    def on_diag(self, msg):
        for st in msg.status:
            level = LEVELS.get(int.from_bytes(st.level, 'little') if isinstance(st.level, bytes)
                               else st.level, str(st.level))
            if self.last.get(st.name) == level:
                continue
            self.last[st.name] = level
            values = {kv.key: kv.value for kv in st.values}
            self.out.write(json.dumps({'t': round(time.time(), 2), 'name': st.name, 'level': level,
                                       'message': st.message, 'values': values},
                                      ensure_ascii=False) + '\n')


def main():
    rclpy.init()
    node = DiagLogger(sys.argv[1] if len(sys.argv) > 1 else 'health.jsonl')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
