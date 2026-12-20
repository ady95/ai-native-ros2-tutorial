#!/usr/bin/env bash
# 실습 저장소의 ROS 2 작업 공간을 모두 따로 빌드하고 결과를 표로 남긴다 (부록 B).
# 배포판을 바꾼 뒤 "책 코드가 그대로 빌드되는가"를 한 번에 확인하는 용도.
# 사용법(컨테이너 안, 저장소 루트에서): tutorials/appendix_b_lyrical/build_all.sh [결과 폴더]
# 작업 공간은 /tmp에 복사해서 빌드한다. 결과(summary.csv, 로그)만 결과 폴더에 남긴다.
cd "$(dirname "$0")/../.."
OUT="${1:-tutorials/appendix_b_lyrical/results_$ROS_DISTRO}"
mkdir -p "$OUT" && OUT="$(cd "$OUT" && pwd)"   # 작업 공간으로 cd해도 쓰이도록 절대 경로로
echo "workspace,result,seconds,warnings" > "$OUT/summary.csv"

# 작업 공간 = package.xml 위의 src/ 폴더의 부모. src/ 밑이 아니면 패키지 폴더 자체
find tutorials -name package.xml -not -path "*/build/*" -not -path "*/install/*" \
  | sed -E 's#/src/.*##; s#/package.xml$##' | sort -u | while read -r ws; do
  name=$(echo "$ws" | tr / _)
  tmp="/tmp/ba/$name"
  rm -rf "$tmp" && mkdir -p "$tmp/src"
  if [ -d "$ws/src" ]; then cp -r "$ws/src/." "$tmp/src/"; else cp -r "$ws" "$tmp/src/"; fi
  start=$(date +%s)
  (cd "$tmp" && colcon build --event-handlers console_direct+ > "$OUT/$name.log" 2>&1)
  rc=$?
  warn=$(grep -ciE "warning|deprecated" "$OUT/$name.log")
  res=OK; [ $rc -ne 0 ] && res=FAIL
  echo "$ws,$res,$(( $(date +%s) - start )),$warn" | tee -a "$OUT/summary.csv"
done
echo "ROS_DISTRO=$ROS_DISTRO  OK $(grep -c ',OK,' "$OUT/summary.csv")  FAIL $(grep -c ',FAIL,' "$OUT/summary.csv")"
