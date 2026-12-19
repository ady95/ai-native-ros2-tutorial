#!/usr/bin/env bash
# 시뮬레이터 자동 라벨(make_yolo_data.py)로 YOLO11n을 미세 조정한다. ultralytics가 설치된 환경에서 실행.
# 사용법: ./train_yolo.sh <데이터 폴더> [에폭, 기본 40]   결과: yolo/best.pt
cd "$(dirname "$0")" || exit 1
DATA=$(cd "${1:?데이터 폴더}" && pwd); EPOCHS=${2:-40}
yolo detect train model=yolo11n.pt data="$DATA/data.yaml" epochs="$EPOCHS" imgsz=640 batch=16 workers=0 \
  device=0 project="$PWD/results/yolo_train" name=run exist_ok=True plots=False
mkdir -p yolo && cp results/yolo_train/run/weights/best.pt yolo/best.pt && echo "saved yolo/best.pt"
