#!/usr/bin/env bash
# 연결부 조정 — 게이트 u_max 를 바꿔 가며 순수 RL 게이트 구간을 여러 판 (Git Bash 에서)
#   bash tools/adapt_gate_sweep.sh "0.9 0.75" 3
HERE=$(cd "$(dirname "$0")/.." && pwd)
for U in $1; do
  for n in $(seq 1 ${2:-3}); do
    echo "##### umax $U  #$n"
    MFILE=tools/run_adapt_gate.m SIDE_SEC=260 TAG=ug${U}_$n PILOT_ARGS="--umax $U" bash "$HERE/tools/p3_run.sh" 11
  done
done
