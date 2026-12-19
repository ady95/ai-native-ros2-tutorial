#!/usr/bin/env python3
"""미세 조정한 SmolVLA를 HTTP로 서비스한다. lerobot이 설치된 GPU 환경에서 실행한다.

ROS 쪽(vla_eval.py)이 관측을 POST /act로 보내면 행동 묶음을 돌려준다.
  요청: {"camera1": PNG base64, "camera2": PNG base64, "state": [7], "task": "..."}
  응답: {"actions": [[7] x chunk_size], "infer_s": 추론 시간}
사용법: python policy_server.py <체크포인트의 pretrained_model 폴더> --port 8045
"""
import argparse
import base64
import io
import json
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

import numpy as np
import torch
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
from PIL import Image

DEV = 'cuda' if torch.cuda.is_available() else 'cpu'


def to_tensor(b64):
    rgb = np.asarray(Image.open(io.BytesIO(base64.b64decode(b64))).convert('RGB'),
                     dtype=np.float32) / 255.0
    return torch.from_numpy(rgb).permute(2, 0, 1)      # (3, H, W), 0~1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('model')
    ap.add_argument('--port', type=int, default=8045)
    args = ap.parse_args()
    policy = SmolVLAPolicy.from_pretrained(args.model).to(DEV).eval()
    pre, post = make_pre_post_processors(policy.config, args.model)

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            req = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            obs = {'observation.images.camera1': to_tensor(req['camera1']),
                   'observation.images.camera2': to_tensor(req['camera2']),
                   'observation.state': torch.tensor(req['state'], dtype=torch.float32),
                   'task': req['task']}
            t = time.perf_counter()
            with torch.inference_mode():
                chunk = post(policy.predict_action_chunk(pre(obs)))
            body = json.dumps({'actions': chunk[0].float().cpu().numpy().round(5).tolist(),
                               'infer_s': round(time.perf_counter() - t, 3)}).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

    print(f'ready on :{args.port} ({DEV})', flush=True)
    HTTPServer(('127.0.0.1', args.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
