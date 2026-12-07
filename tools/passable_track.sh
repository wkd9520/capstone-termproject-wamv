#!/usr/bin/env bash
# passable_track.sh RUN.csv — 과제 제공 TP_haeyang/passable.py --track 으로 항적의 선체-장애물 여유를 잰다
# (WSL 안에서 돈다. CSV 는 t,x_n(북),y_n(동),psi[rad] — tp_eval 이 쓰는 형식과 같다)
set -e
CSV="$1"
PNG="${CSV%.csv}_passable.png"
cd ${CAPSTONE_DIR:-$HOME/Capstone-Design}/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang
python3 passable.py --track "$CSV" --png "$PNG" 2>&1 | grep -v "^\s*$"
echo "PNG: $PNG"
