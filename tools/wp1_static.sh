#!/usr/bin/env bash
# WP1 에서 바로 RL 도킹 — 정지 시험 (2026-11-30, WSL 에서. 가제보는 떠 있고 배는 풀지 않은 채)
#   RL 출발점 (서 동 -3.4 · 북 7.4 / 동 +3.4 · 북 7.4, 북향) 에 배를 놓고 지정 표식마다
#   placard_judge (22 m 에서 표식을 맞히나) + rl_pilot 도킹 정책 (지정 베이 쪽으로 조향하나) 을 SEC 초
#   bash tools/wp1_static.sh OUTDIR SEC
OUT=${1:-/tmp/wp1s}; SEC=${2:-15}
HERE=$(cd "$(dirname "$0")/.." && pwd)
TPH=${CAPSTONE_DIR:-$HOME/Capstone-Design}/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
mkdir -p "$OUT"
for i in $(seq 1 60); do ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2; done
python3 "$HERE/ros/tp_perception/cloud_band_scan.py" > "$OUT/band.log" 2>&1 & B=$!
for POS in "W -3.4" "E 3.4"; do
  set -- $POS; side=$1; east=$2
  (cd "$TPH" && bash goto.sh -- "$east" 7.4 90) > "$OUT/goto_$side.log" 2>&1
  sleep 4
  echo "##### 출발점 $side (동 $east · 북 7.4 · 북향)"
  timeout 6 ros2 topic echo --once /wamv/sensors/position/ground_truth_odometry --field pose.pose.position 2>/dev/null | head -3
  for T in "파랑 네모" "초록 원형" "빨강 삼각형"; do
    set -- $T; tag=${side}_$1$2
    python3 "$HERE/ros/tp_perception/placard_judge.py" --color $1 --shape $2 --log "$OUT/pl_$tag.csv" > "$OUT/pl_$tag.log" 2>&1 & J=$!
    python3 "$HERE/rl/rl_pilot.py" --force-mode 4 --dock-shape $2 --log "$OUT/dk_$tag" > "$OUT/dk_$tag.log" 2>&1 & P=$!
    sleep "$SEC"
    kill -TERM $P $J; sleep 2
    echo "== $T"
    python3 - "$OUT/pl_$tag.csv" "$OUT/dk_$tag.csv" <<'PY'
import csv, sys
def rows(f):
    out = []
    try:
        for r in csv.DictReader(open(f)):
            d = {}
            for k, v in r.items():
                try:
                    d[k] = float(v)
                except (TypeError, ValueError):
                    d[k] = v
            out.append(d)
    except FileNotFoundError:
        pass
    return out
pl = rows(sys.argv[1])
if pl:
    m1 = [r for r in pl if r.get('match') == 1.0]
    m2 = [r for r in pl if r.get('match') == 2.0]
    b = sum(r['bearing_deg'] for r in m1) / len(m1) if m1 else float('nan')
    print(f'  표식 판정 {len(pl)} 번 · 색+모양 일치 {len(m1)} · 색만 {len(m2)} · 일치 방위 평균 {b:+.1f}°  마지막 seen: {pl[-1].get("seen")}')
dk = [r for r in rows(sys.argv[2]) if isinstance(r.get('o1_7'), float)]
if dk:
    n = len(dk); av = lambda k: sum(r[k] for r in dk) / n
    print(f'  RL 결정 {n}  표식 보임 {av("o1_7"):.2f}  화면X {av("o1_8"):+.2f}  화면Y {av("o1_9"):+.2f}  '
          f'스로틀 {av("thr_raw"):+.2f}  조향 {av("str_raw"):+.2f}  적중 {av("hits"):.0f}')
PY
  done
done
kill $B; wait 2>/dev/null
echo static-done
