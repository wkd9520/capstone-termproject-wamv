#!/usr/bin/env bash
# G5 지날 때 '왼쪽 빨강' 정지 시험 (2026-11-30, WSL. 가제보는 떠 있고 배는 풀지 않은 채)
#   자세마다 rl_pilot (게이트 모드 강제) 를 크기 검사 끔 (--size-ratio 0, 예전) · 켬 (기본) 으로 SEC 초씩 → 빨강 · 초록 관측 평균
#   bash tools/g5_static.sh OUTDIR SEC ["rl_pilot 인자 A" "인자 B" ...]   (없으면 크기 검사 끔 · 켬)
OUT=${1:-/tmp/g5s}; SEC=${2:-8}; shift 2
[ $# -eq 0 ] && set -- "--size-ratio 0" "--size-ratio 0.5"
VARS=("$@")
HERE=$(cd "$(dirname "$0")/.." && pwd)
TPH=${CAPSTONE_DIR:-$HOME/Capstone-Design}/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2; done
python3 "$HERE/ros/tp_perception/cloud_band_scan.py" > "$OUT/band.log" 2>&1 & B=$!
#  자세: 이름 동 북 ENU선수각(deg) — 가제보 기록의 G5 근처 자세 (선수 NED −31° = ENU 121°) 와 대조용 G4 앞 · G6 앞
for P in "G4abeam 0.7 -9.5 112" "G4past 0.0 -8.0 115" "G5near -1.0 -6.0 121" "G5line -2.0 -4.0 122" "G6front -2.6 -2.0 90"; do
  set -- $P; nm=$1
  (cd "$TPH" && bash goto.sh -- "$2" "$3" "$4") > /dev/null 2>&1
  sleep 4
  for vi in "${!VARS[@]}"; do
    tag=${nm}_v$vi
    python3 "$HERE/rl/rl_pilot.py" --force-mode 1 --k 11 ${VARS[$vi]} --log "$OUT/$tag" > "$OUT/$tag.log" 2>&1 & Pp=$!
    sleep "$SEC"; kill -TERM $Pp; sleep 1
    python3 - "$OUT/$tag.csv" "$tag" <<'PY'
import csv, sys
rows = []
for r in csv.DictReader(open(sys.argv[1])):
    try:
        rows.append({k: float(v) for k, v in r.items()})
    except (TypeError, ValueError):
        pass
if not rows:
    print(f'  {sys.argv[2]:14s} 결정 없음'); sys.exit()
n = len(rows); av = lambda k: sum(r[k] for r in rows) / n
print(f'  {sys.argv[2]:14s} 결정 {n:2d} | 초록 보임 {av("o1_4"):.2f} x {av("o1_5"):+.2f} d {av("o1_6")*132:5.1f} m | '
      f'빨강 보임 {av("o1_7"):.2f} x {av("o1_8"):+.2f} d {av("o1_9")*132:5.1f} m | 조향 {av("str_raw"):+.2f}')
PY
  done
done
kill $B; wait 2>/dev/null
echo g5-static-done
