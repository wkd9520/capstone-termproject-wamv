#!/usr/bin/env bash
# 연결부 조정 줄인 묶음 (Git Bash) — 게이트 앞당김 0.9 s 2판 + 도킹 베이 3 (u_max_dock 0.6 · 앞당김 1.0) 1판씩
HERE=$(cd "$(dirname "$0")/.." && pwd)
for n in 1 2; do
  echo "##### gate lead 0.9  #$n"
  MFILE=tools/run_adapt_gate_L09.m SIDE_SEC=230 TAG=gl09_$n bash "$HERE/tools/p3_run.sh" 11
done
echo "##### dock umax 0.6  bay 3"
MFILE=tools/run_adapt_dock_b3_L0.m SIDE_SEC=400 TAG=du06_3 DOCK_COLOR=빨강 DOCK_SHAPE=삼각형 PILOT_ARGS="--umax-dock 0.6" bash "$HERE/tools/p3_run.sh" 11
echo "##### dock lead 1.0  bay 3"
MFILE=tools/run_adapt_dock_b3_L10.m SIDE_SEC=400 TAG=dl10_3 DOCK_COLOR=빨강 DOCK_SHAPE=삼각형 bash "$HERE/tools/p3_run.sh" 11
