#!/usr/bin/env bash
# check_contacts.sh — rec_contacts.py 가 접촉을 실제로 잡는지 시험한다 (가제보가 떠 있고 배가 풀린 상태)
#   배를 게이트 1 빨강 부표(동 4.5 · 북 −26) 위에 순간이동시켜 일부러 겹치게 하고 20 s 기록한다
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1
python3 "$HERE/rec_contacts.py" /tmp/check_contacts.csv 20 &
P=$!
sleep 4
cd ${CAPSTONE_DIR:-$HOME/Capstone-Design}/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang
bash goto.sh -- 4.5 -26 90 2>&1 | tail -1
wait $P
