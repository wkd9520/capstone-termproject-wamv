#!/usr/bin/env bash
# P6 회피기 정지 시험 — 가제보를 띄우고 tools/avoid_static.sh 를 돌린 뒤 끈다 (Git Bash). wp1_dock.sh 와 같은 꼴
#   bash tools/avoid_static_run.sh [SEC]
SEC=${1:-8}
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
OUT=/tmp/p3keep/p6s_$(date +%H%M)
export MSYS_NO_PATHCONV=1
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 5"
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/p6s_gz.log 2>&1" &
wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && bash tools/avoid_static.sh $OUT $SEC"
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1"
echo "기록 $OUT"
