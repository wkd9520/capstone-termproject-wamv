#!/usr/bin/env bash
# P3 · P4 · P6 VRX 실행 보조 — 띠 스캔 · rl_pilot · 색 판정 · 표식 판정(DOCK_COLOR · DOCK_SHAPE) · 장애물 회피 노드 (AVOID=0 이면 뺌) · 접촉 기록을 띄우고 배를 풀어 준다 (WSL 에서, 끝까지 기다림)
#   bash tools/p3_side.sh OUTDIR SECONDS [rl_pilot 인자...]
OUT=${1:-/tmp/p3}; SEC=${2:-200}; shift 2
HERE=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
for i in $(seq 1 60); do
  ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2
done
python3 "$HERE/ros/tp_perception/cloud_band_scan.py" > "$OUT/band.log" 2>&1 & B=$!
DC=${DOCK_COLOR:-초록}; DS=${DOCK_SHAPE:-원형}
python3 "$HERE/rl/rl_pilot.py" --log "$OUT/gate" --dock-shape "$DS" "$@" > "$OUT/pilot.log" 2>&1 & P=$!
Q=; V=
if [ "${VLM:-0}" = "1" ]; then      # 가산 F2 — 베이를 고르는 모드 (2 · 3) 에서는 VLM 이 표식을 판정 (안 되면 그 노드가 OpenCV 로)
  Q="--quiet-modes 2,3"
  python3 "$HERE/ros/tp_perception/vlm_judge.py" --color "$DC" --shape "$DS" --log "$OUT/vlm.csv" ${VLM_ARGS:-} > "$OUT/vlm.log" 2>&1 & V=$!
fi
python3 "$HERE/ros/tp_perception/placard_judge.py" --color "$DC" --shape "$DS" --log "$OUT/placard.csv" $Q > "$OUT/placard.log" 2>&1 & J=$!
python3 "$HERE/ros/tp_perception/search_color.py" --log "$OUT/search_color.csv" > "$OUT/search_color.log" 2>&1 & S=$!
A=
if [ "${AVOID:-1}" != "0" ]; then   # P6 회피 노드 — mode 12 (Avoid) 에서만 /vfh/oa_flag 를 세움 (2026-12-01)
  python3 "$HERE/ros/tp_avoid/obs_avoid.py" --log "$OUT/avoid" ${AVOID_ARGS:-} > "$OUT/avoid.log" 2>&1 & A=$!
fi
G=
if [ "${BAG:-0}" = "1" ]; then      # 원자료 기록 (회피기 재생 분석용)
  ros2 bag record -o "$OUT/bag" /tp/band_scan /tp/band_scan_level /wamv/sensors/gps/gps/fix /wamv/sensors/imu/imu/data /usv/mission/mode     /vfh/command /vfh/oa_flag /wamv/sensors/position/ground_truth_odometry > "$OUT/bag.log" 2>&1 & G=$!
fi
python3 "$HERE/tools/rec_contacts.py" "$OUT/contacts.csv" "$SEC" > "$OUT/contacts.log" 2>&1 & C=$!
sleep 4
gz topic -t /vrx/release -m gz.msgs.Empty -p ""
echo side-ready
sleep "$SEC"
kill -TERM $P $S $B $J $A $V 2>/dev/null; [ -n "$G" ] && kill -INT $G 2>/dev/null
wait 2>/dev/null
echo side-done
