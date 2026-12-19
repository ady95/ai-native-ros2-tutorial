#!/usr/bin/env bash
# smolvla_base를 시연 데이터(to_lerobot.py 결과)로 미세 조정한다. lerobot[smolvla]가 설치된 GPU 환경에서 실행.
# 사용법: vla/train.sh <데이터셋 폴더> <출력 폴더> [학습 단계, 기본 6000]
DS=${1:?데이터셋}; OUT=${2:?출력}; STEPS=${3:-6000}
lerobot-train --policy.path=lerobot/smolvla_base \
  --dataset.repo_id=local/pp45 --dataset.root="$DS" \
  --batch_size=32 --steps="$STEPS" --save_freq=2000 --log_freq=100 \
  --output_dir="$OUT" --job_name=pp45 --policy.device=cuda --policy.push_to_hub=false \
  --trackio.enable=false
