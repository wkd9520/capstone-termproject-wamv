#!/usr/bin/env bash
# 연결부 조정 묶음 실행 (Git Bash) — 게이트 앞당김 3판 + 도킹 (기본 · u_max_dock 0.6 · 앞당김 1.0) × 베이 1·2·3
HERE=$(cd "$(dirname "$0")/.." && pwd)
C=(x 파랑 초록 빨강); S=(x 네모 원형 삼각형)
for n in 1 2 3; do
  echo "##### gate lead 0.9  #$n"
  MFILE=tools/run_adapt_gate_L09.m SIDE_SEC=230 TAG=gl09_$n bash "$HERE/tools/p3_run.sh" 11
done
for b in 1 2 3; do
  echo "##### dock base  bay $b"
  MFILE=tools/run_adapt_dock_b${b}_L0.m SIDE_SEC=400 TAG=db_$b DOCK_COLOR=${C[$b]} DOCK_SHAPE=${S[$b]} bash "$HERE/tools/p3_run.sh" 11
  echo "##### dock umax 0.6  bay $b"
  MFILE=tools/run_adapt_dock_b${b}_L0.m SIDE_SEC=400 TAG=du06_$b DOCK_COLOR=${C[$b]} DOCK_SHAPE=${S[$b]} PILOT_ARGS="--umax-dock 0.6" bash "$HERE/tools/p3_run.sh" 11
  echo "##### dock lead 1.0  bay $b"
  MFILE=tools/run_adapt_dock_b${b}_L10.m SIDE_SEC=400 TAG=dl10_$b DOCK_COLOR=${C[$b]} DOCK_SHAPE=${S[$b]} bash "$HERE/tools/p3_run.sh" 11
done
