#!/usr/bin/env bash
# P3 실행 (k 비교 · 전 구간 공용, MFILE · SIDE_SEC · TAG 로 바꿈) — k 마다 Gazebo 새로 띄움 → 보조 노드(rl_pilot --k) → Simulink 폐루프 70 s → 요약 (Git Bash 에서)
# 그래픽: wsl.exe 의 bash -lc 는 비대화형이라 ~/.bashrc 의 GPU 설정(NVIDIA)을 건너뛴다 → 여기서 직접 준다 (안 주면 내장 AMD 로 그림)
#   bash tools/p3_sweep.sh 11 24
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
export MSYS_NO_PATHCONV=1
for K in "$@"; do
  echo "===== k = $K"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 5"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/p3_gz_k$K.log 2>&1" &
  G=$!
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && DOCK_COLOR=${DOCK_COLOR:-초록} DOCK_SHAPE=${DOCK_SHAPE:-원형} bash tools/p3_side.sh /tmp/p3keep/k$K$TAG ${SIDE_SEC:-200} --k $K ${PILOT_ARGS:-}" > /dev/null 2>&1 &
  S=$!
  wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
  bash "$HERE/tools/mlrun.sh" ${MFILE:-tools/run_p3_vrx2.m} "results/p3_k$K${TAG}.log" 150 | grep -E "EXIT|rror|RTF|  G[1-6]|순서대로|s  [A-Z][a-zA-Z0-9]+ +[(]|  빨강|  초록|  노랑|경계|접촉|  게이트 |RL 지령|동기|저장|도킹|베이|선체 중심|Dock 모드|확정|감시|최소 여유|LOS 넘김"
  wait $S
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cut -d, -f3 /tmp/p3keep/k$K$TAG/contacts.csv | sort | uniq -c | sed 1d"
done
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 5"
wait
