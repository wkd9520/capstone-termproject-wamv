#!/usr/bin/env bash
# 게이트 N 판 — 판마다 가제보를 새로 띄운다 (Git Bash). 판 사이 순간이동이 부표에 걸린 배를 못 옮기던 문제 (2026-11-30) 대신
#   bash tools/gate_fresh.sh N "MATLAB struct 식" TAG
#   예) bash tools/gate_fresh.sh 3 "struct('gate_guard_on',1)" g6guard
#   rl_pilot 인자 더하기: RL_ARGS="--mem-sec 2" bash tools/gate_fresh.sh 3 "struct()" mem
N=${1:-3}; OVR=${2:-struct()}; TAG=${3:-gate}
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
export MSYS_NO_PATHCONV=1
for n in $(seq 1 "$N"); do
  OUT=/tmp/p3keep/${TAG}_${n}_$(date +%H%M)
  echo "########## 판 $n / $N  ($OVR)"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 5"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/gfresh_gz.log 2>&1" &
  wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && bash tools/p3_side.sh $OUT 400 --k 11 ${RL_ARGS:-}" > /dev/null 2>&1 &
  wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
  printf "gate_ovr = %s;\ngate_tag = '%s_%d';\nrun(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'tools', 'run_gate_one.m'));\n" "$OVR" "$TAG" "$n" > "$HERE/results/gfresh_run.m"
  bash "$HERE/tools/mlrun.sh" results/gfresh_run.m results/gate_fresh_$n.log 400 | grep -E "EXIT|실행 실패|===== 결과|  G[1-6] |동기|여유 G4|G4→G5"
  wsl.exe -d "$TP_DISTRO" -- bash -lc "pkill -INT -f '[r]ec_contacts.py'; pkill -f '[p]3_side.sh'; pkill -f '[r]l_pilot.py'; pkill -f '[p]lacard_judge.py'; pkill -f '[s]earch_color.py'; pkill -f '[c]loud_band_scan.py'; sleep 2" 2>/dev/null
  echo "  접촉:"
  wsl.exe -d "$TP_DISTRO" -- python3 - "$OUT/contacts.csv" <<'PY'
import csv, sys
cnt = {}
rows = list(csv.reader(open(sys.argv[1])))
for r in rows[1:]:
    if len(r) < 3:
        continue
    o = (r[2] if 'wamv' in r[1] else r[1]).split('::')[0]
    t = float(r[0]); s = cnt.setdefault(o, [0, t, t]); s[0] += 1; s[2] = t
for o, (k, a, b) in cnt.items():
    print(f'    {o:16s} ×{k:6d}  가제보 t {a:6.1f} ~ {b:6.1f}')
if not cnt:
    print('    없음')
PY
done
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 3"
wait
echo "########## 끝"
