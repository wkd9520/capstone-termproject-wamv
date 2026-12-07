#!/usr/bin/env bash
# P4 정지 시험 — goto.sh dock 자리에서 지정 표식마다 placard_judge + rl_pilot(도킹 모드 강제) 를 SEC 초 (WSL 에서)
#   bash tools/p4_static.sh OUTDIR SEC
OUT=${1:-/tmp/p4s}; SEC=${2:-20}
HERE=$(cd "$(dirname "$0")/.." && pwd)
TPH=${CAPSTONE_DIR:-$HOME/Capstone-Design}/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2; done
(cd "$TPH" && bash goto.sh dock) > "$OUT/goto.log" 2>&1
sleep 4
timeout 6 ros2 topic echo --once /wamv/sensors/position/ground_truth_odometry --field pose.pose 2>/dev/null | head -9
python3 "$HERE/ros/tp_perception/cloud_band_scan.py" > "$OUT/band.log" 2>&1 & B=$!
for T in "초록 원형" "빨강 삼각형" "파랑 네모"; do
  set -- $T; tag=$1$2
  python3 "$HERE/ros/tp_perception/placard_judge.py" --color $1 --shape $2 --log "$OUT/pl_$tag.csv" > "$OUT/pl_$tag.log" 2>&1 & J=$!
  python3 "$HERE/rl/rl_pilot.py" --force-mode 4 --dock-shape $2 --log "$OUT/dk_$tag" > "$OUT/dk_$tag.log" 2>&1 & P=$!
  sleep "$SEC"
  kill -TERM $P $J; sleep 2
  echo "== $T"
  tail -2 "$OUT/pl_$tag.csv"
  python3 - "$OUT/dk_$tag.csv" <<'PY'
import csv, sys
rows = []
for r in csv.DictReader(open(sys.argv[1])):
    try:
        rows.append({k: float(v) for k, v in r.items()})
    except (TypeError, ValueError):
        pass
if rows:
    n = len(rows)
    av = lambda k: sum(r[k] for r in rows) / n
    print(f'  결정 {n}  표식 보임 {av("o1_7"):.2f}  화면X {av("o1_8"):+.2f}  화면Y {av("o1_9"):+.2f}  '
          f'스로틀 {av("thr_raw"):+.2f}  조향 {av("str_raw"):+.2f}  적중 {av("hits"):.0f}')
PY
done
kill $B; wait 2>/dev/null
