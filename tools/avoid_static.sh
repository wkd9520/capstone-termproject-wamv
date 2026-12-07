#!/usr/bin/env bash
# P6 회피기 정지 시험 (WSL, 가제보는 떠 있고 배는 풀지 않은 채) — 2026-12-01
#   장애물 구간 자세 일곱 곳으로 순간이동해 SEC 초씩 obs_avoid.py (--force) 를 돌리고
#   자세마다 고른 목표 · 선수각 지령 · 속력 · 골짜기 수, GPS·IMU 자세와 실제 (odom) 의 차를 찍는다.
#   격자 기억은 자세를 옮겨도 이어진다 (서쪽으로 가며 차례대로 — 실제 주행처럼)
#   bash tools/avoid_static.sh OUTDIR [SEC]
OUT=${1:-/tmp/p6s}; SEC=${2:-8}
HERE=$(cd "$(dirname "$0")/.." && pwd)
TPH=${CAPSTONE_DIR:-$HOME/Capstone-Design}/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2; done
python3 "$HERE/ros/tp_perception/cloud_band_scan.py" > "$OUT/band.log" 2>&1 & B=$!
python3 "$HERE/ros/tp_avoid/obs_avoid.py" --force --log "$OUT/avoid" > "$OUT/avoid.log" 2>&1 & A=$!
: > "$OUT/marks.txt"
#  이름 동 북 ENU선수각 — 기대: 목표 번호 k · 대략 갈 쪽
for P in "1_WP2쪽 -24 -15 180" "2_진입직후 -32 -15 180" "3_열1지나 -39 -20 270" "4_열2남끝 -44 -37 180" \
         "5_열2지나 -49 -30 90" "6_열3지나 -59 -20 270" "7_종료앞 -67 -38 180"; do
  set -- $P
  (cd "$TPH" && bash goto.sh -- "$2" "$3" "$4") > /dev/null 2>&1
  sleep 3
  echo "$1 $(date +%s.%N) $2 $3 $4" >> "$OUT/marks.txt"
  sleep "$SEC"
done
echo "end $(date +%s.%N)" >> "$OUT/marks.txt"
kill -INT $A; sleep 2; kill $B; wait 2>/dev/null
python3 - "$OUT" <<'PY'
import csv, math, sys
out = sys.argv[1]
marks = [l.split() for l in open(f'{out}/marks.txt') if l.strip()]
rows = list(csv.DictReader(open(f'{out}/avoid.csv')))
for i in range(len(marks) - 1):
    nm, t0 = marks[i][0], float(marks[i][1])
    t1 = float(marks[i + 1][1])
    t_end = t1 - (0.5 if marks[i + 1][0] == 'end' else 7)
    R = [r for r in rows if t0 + 1 <= float(r['t_wall']) <= t_end]   # goto.sh 는 옮긴 뒤 3 s + 여기서 3 s 쉼 → 다음 옮김은 t1 − 6 s
    if not R:
        print(f'  {nm:12s} 기록 없음'); continue
    f = lambda k: [float(r[k]) for r in R]
    av = lambda k: sum(f(k)) / len(R)
    de = av('e') - av('odom_e'); dn = av('n') - av('odom_n')
    dy = math.degrees(math.atan2(math.sin(av('yaw') - av('odom_yaw')), math.cos(av('yaw') - av('odom_yaw'))))
    hd = math.degrees(math.atan2(sum(math.sin(x) for x in f('hd')), sum(math.cos(x) for x in f('hd'))))
    r = R[-1]
    print(f"  {nm:12s} 자세 E {av('e'):6.1f} N {av('n'):6.1f} (odom 차 {de:+.2f} {dn:+.2f} m, {dy:+.1f}°) | 목표 k{r['k']} "
          f"{r['src']:6s} ({float(r['goal_e']):.1f}, {float(r['goal_n']):.1f}) | 지령 {hd:6.0f}° u {av('u'):.2f} | "
          f"골짜기 {r['n_valley']} 막힘칸 {r['blocked']} 빈거리 {float(r['free']):.1f} 최근접 {av('dmin'):.1f}")
PY
echo avoid-static-done
