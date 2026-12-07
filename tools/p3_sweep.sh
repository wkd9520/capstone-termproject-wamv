#!/usr/bin/env bash
# P3 축척 k 비교 — k 마다 Gazebo 새로 띄움 → 보조 노드(rl_pilot --k) → Simulink 폐루프 70 s → 요약 (Git Bash 에서)
#   bash tools/p3_sweep.sh 11 24
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
export MSYS_NO_PATHCONV=1
for K in "$@"; do
  echo "===== k = $K"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 5"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/p3_gz_k$K.log 2>&1" &
  G=$!
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && bash tools/p3_side.sh /tmp/p3keep/k$K 200 --k $K" > /dev/null 2>&1 &
  S=$!
  wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
  bash "$HERE/tools/mlrun.sh" tools/run_p3_vrx2.m "results/p3_k$K.log" 150 | grep -E "EXIT|rror|RTF|  G[1-6]|순서대로|  게이트 |RL 지령|동기|저장"
  wait $S
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cut -d, -f3 /tmp/p3keep/k$K/contacts.csv | sort | uniq -c | sed 1d"
done
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 5"
wait
