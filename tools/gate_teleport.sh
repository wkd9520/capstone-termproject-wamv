#!/usr/bin/env bash
# 게이트 순수 RL N 판 (Git Bash) — Gazebo 한 번 띄우고 MATLAB 한 세션에서 판마다 순간이동
#   bash tools/gate_teleport.sh 3
N=${1:-3}
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
OUT=/tmp/p3keep/gtel_$(date +%H%M)
export MSYS_NO_PATHCONV=1
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; mkdir -p ~/tp_tools; cp \"$W/tools/teleport_start.sh\" ~/tp_tools/; rm -f /tmp/tp_teleport_marks.txt; sleep 5"
# 그래픽: 비대화형 bash 는 ~/.bashrc 의 NVIDIA 설정을 건너뛰므로 직접 준다
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/gtel_gz.log 2>&1" &
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && bash tools/p3_side.sh $OUT $((N*110+150)) --k 11" > /dev/null 2>&1 &
S=$!
wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
wsl.exe -d "$TP_DISTRO" -- bash -lc "nvidia-smi --query-compute-apps=process_name,used_memory --format=csv,noheader 2>/dev/null; nvidia-smi --query-gpu=utilization.gpu,memory.used --format=csv,noheader"
printf "n_run_gate = %d;\nrun(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'tools', 'run_gate_teleport.m'));\n" "$N" > "$HERE/results/gtel_run.m"   # 한글 경로를 파일에 적지 않는다 (MATLAB 이 문자 오류를 냄)
bash "$HERE/tools/mlrun.sh" results/gtel_run.m results/gate_teleport.log 400 | grep -E "EXIT|rror|=====|RTF|  G[1-6]|순서대로|  게이트 |RL 지령|LOS 넘김|동기|저장|판 [0-9]"
wait $S
echo "## 접촉 (가제보 시각, 순간이동 시각: $(wsl.exe -d "$TP_DISTRO" -- cat /tmp/tp_teleport_marks.txt 2>/dev/null | tr '\n' ' '))"
wsl.exe -d "$TP_DISTRO" -- bash -lc "awk -F, 'NR>1{print int(\$1/10)*10, \$3}' $OUT/contacts.csv | sort -n | uniq -c | head -40"
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 3"
wait
