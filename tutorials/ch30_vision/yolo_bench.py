#!/usr/bin/env python3
"""
YOLO 추론 시간을 CPU와 GPU에서 잰다(ROS 없이 영상 파일 하나로).

사용법(가상 환경의 python으로):
  ~/venvs/yolo/bin/python yolo_bench.py frame.png --models yolo11n.pt yolo11s.pt -n 100
"""
import argparse
import json
import statistics
import time

import cv2


def bench(model, img, device, n, imgsz):
    """첫 호출(준비) 시간과 이후 n회 추론 시간(ms) 통계를 돌려준다."""
    t = time.perf_counter()
    model.predict(img, device=device, imgsz=imgsz, verbose=False)
    first = (time.perf_counter() - t) * 1000
    times = []
    for _ in range(n):
        t = time.perf_counter()
        r = model.predict(img, device=device, imgsz=imgsz, verbose=False)[0]
        times.append((time.perf_counter() - t) * 1000)
    times.sort()
    found = sorted({r.names[int(c)] for c in r.boxes.cls})
    return {'device': device, 'first_ms': round(first, 1),
            'median_ms': round(statistics.median(times), 1),
            'p95_ms': round(times[int(0.95 * (n - 1))], 1),
            'fps': round(1000 / statistics.median(times), 1), 'found': found}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('image')
    ap.add_argument('--models', nargs='+', default=['yolo11n.pt'])
    ap.add_argument('--devices', nargs='+', default=['cpu', 'cuda:0'])
    ap.add_argument('-n', type=int, default=100)
    ap.add_argument('--imgsz', type=int, default=640)
    args = ap.parse_args()

    import torch
    from ultralytics import YOLO
    img = cv2.imread(args.image)
    out = {'torch': torch.__version__, 'cuda': torch.cuda.is_available(),
           'cpu_threads': torch.get_num_threads(), 'results': []}
    for name in args.models:
        model = YOLO(name)
        for dev in args.devices:
            if dev.startswith('cuda') and not torch.cuda.is_available():
                continue
            out['results'].append({'model': name, **bench(model, img, dev, args.n, args.imgsz)})
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
