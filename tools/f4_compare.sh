#!/usr/bin/env bash
# f4_compare.sh — 가산 F4 비교 주행: 판마다 가제보를 새로 띄워 (run_all.sh → Run → stop.sh) RL · 고전을 번갈아 N 판씩
#   bash tools/f4_compare.sh [N=3] [T=180]        (Git Bash, MATLAB R2024b — tools/mlrun.sh)
#   판 사이 순간이동을 쓰지 않는다 — 앞 판 속도가 남아 배가 밀린 채 시작하는 일을 막음 (2026-12-07 시험에서 겪음)
#   결과: docs/f4/compare_runs.csv (판마다 한 줄) → python tools/f4_table.py 로 표
cd "$(dirname "$0")/.." || exit 1
N=${1:-3}; T=${2:-180}
LOG=results/f4_runs; mkdir -p "$LOG"
for n in $(seq 1 "$N"); do
  for cfg in RL CL; do
    echo "===== $cfg $n / $N  $(date +%H:%M:%S)"
    CAM_VIEW=0 AVOID_VIEW=0 bash run_all.sh $((T + 600)) > "$LOG/run_all_${cfg}${n}.log" 2>&1 &
    RA=$!
    for i in $(seq 1 240); do grep -q -E "VRX 준비됨|덜 됐다" "$LOG/run_all_${cfg}${n}.log" 2>/dev/null && break; sleep 1; done
    F4_CFG=$cfg F4_N=$n F4_T=$T bash tools/mlrun.sh tools/f4_compare.m "$LOG/matlab_${cfg}${n}.log" 400 | grep -a -E "EXIT|^F4 |오류"
    bash stop.sh > /dev/null 2>&1
    wait $RA 2>/dev/null
  done
done
echo "끝 — docs/f4/compare_runs.csv"
