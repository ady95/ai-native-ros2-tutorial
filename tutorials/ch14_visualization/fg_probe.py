#!/usr/bin/env python3
"""foxglove_bridge에 접속해 서버 정보와 광고(advertise)된 채널 목록을 출력한다.

Foxglove 앱이 없어도 bridge가 제대로 떴는지 확인할 수 있다. 표준 라이브러리만 쓴다.
사용법: python3 fg_probe.py [포트, 기본 8765] [호스트, 기본 127.0.0.1]
"""
import base64
import json
import os
import socket
import sys
import time


def read_exact(sock, n):
    buf = b''
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('연결이 끊겼습니다')
        buf += chunk
    return buf


def read_frame(sock):
    """웹소켓 프레임 하나를 읽어 (opcode, payload)를 돌려준다. 서버 프레임은 마스킹이 없다."""
    b1, b2 = read_exact(sock, 2)
    opcode, length = b1 & 0x0F, b2 & 0x7F
    if length == 126:
        length = int.from_bytes(read_exact(sock, 2), 'big')
    elif length == 127:
        length = int.from_bytes(read_exact(sock, 8), 'big')
    return opcode, read_exact(sock, length)


def probe(host, port, listen_s=3.0):
    sock = socket.create_connection((host, port), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    sock.sendall((f'GET / HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n'
                  f'Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n'
                  'Sec-WebSocket-Version: 13\r\n'
                  'Sec-WebSocket-Protocol: foxglove.sdk.v1, foxglove.websocket.v1\r\n\r\n').encode())
    header = b''
    while b'\r\n\r\n' not in header:
        header += sock.recv(1)
    status = header.split(b'\r\n')[0].decode()
    proto = [ln for ln in header.decode(errors='replace').split('\r\n')
             if ln.lower().startswith('sec-websocket-protocol')]
    print('핸드셰이크:', status, '/', proto[0] if proto else '')
    if ' 101 ' not in status:
        print(header.decode(errors='replace'))
        return {}

    channels = {}
    end = time.monotonic() + listen_s
    while time.monotonic() < end:
        try:
            opcode, payload = read_frame(sock)
        except socket.timeout:
            break
        if opcode != 1:  # 텍스트(JSON)만 본다
            continue
        msg = json.loads(payload)
        if msg.get('op') == 'serverInfo':
            print('서버:', msg.get('name'))
            print('기능:', ', '.join(msg.get('capabilities', [])))
        elif msg.get('op') == 'advertise':
            for ch in msg['channels']:
                channels[ch['topic']] = ch['schemaName']
    sock.close()
    print(f'광고된 채널 {len(channels)}개')
    for topic in sorted(channels):
        print(f'  {topic:<40} {channels[topic]}')
    return channels


if __name__ == '__main__':
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    host = sys.argv[2] if len(sys.argv) > 2 else '127.0.0.1'
    sys.exit(0 if probe(host, port) else 1)
