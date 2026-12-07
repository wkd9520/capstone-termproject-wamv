#!/usr/bin/env bash
# P3 정지 시험 — 배를 풀지 않은 채 띠 스캔 + rl_pilot(게이트 모드 강제)을 SEC 초 돌려 관측 · 행동을 기록 (WSL 에서)
#   bash tools/p3_static.sh OUTDIR SEC [rl_pilot 인자...]
OUT=${1:-/tmp/p3s}; SEC=${2:-30}; shift 2
HERE=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
for i in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2
done
python3 "$HERE/ros/tp_perception/cloud_band_scan.py" > "$OUT/band.log" 2>&1 &
B=$!
sleep 3
timeout 8 ros2 topic hz /tp/band_scan 2>/dev/null | head -2
python3 "$HERE/rl/rl_pilot.py" --force-mode 1 --log "$OUT/gate" "$@" > "$OUT/pilot.log" 2>&1 &
P=$!
sleep "$SEC"
kill -TERM $P; sleep 2; kill $B
wait 2>/dev/null
tail -3 "$OUT/pilot.log"
wc -l "$OUT/gate.csv"
