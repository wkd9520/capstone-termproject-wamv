#!/usr/bin/env bash
# P2 VRX 실행 보조 — 색 판정 노드 + 접촉 기록기를 띄우고 배를 풀어 준다 (WSL 에서)
#   bash tools/p2_side.sh OUTDIR SECONDS
OUT=${1:-/tmp/p2}; SEC=${2:-800}
HERE=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
python3 "$HERE/ros/tp_perception/search_color.py" --log "$OUT/search_color.csv" > "$OUT/search_color.log" 2>&1 &
echo $! > "$OUT/search_color.pid"
python3 "$HERE/tools/rec_contacts.py" "$OUT/contacts.csv" "$SEC" > "$OUT/contacts.log" 2>&1 &
echo $! > "$OUT/contacts.pid"
sleep 3
gz topic -t /vrx/release -m gz.msgs.Empty -p ""
timeout 6 ros2 topic echo --once /tp/search/blob
echo side-ready
wait
