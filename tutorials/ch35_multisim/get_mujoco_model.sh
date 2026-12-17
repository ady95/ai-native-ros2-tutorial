#!/usr/bin/env bash
# 35장: MuJoCo Menagerie에서 UR5e 모델(MJCF)만 받는다. 기본 위치 ~/work/mujoco_menagerie
set -e
DEST="${1:-$HOME/work/mujoco_menagerie}"
if [ ! -d "$DEST/.git" ]; then
  git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie.git "$DEST"
fi
cd "$DEST" && git sparse-checkout set universal_robots_ur5e
echo "MJCF: $DEST/universal_robots_ur5e/scene.xml ($(git log -1 --format=%h))"
