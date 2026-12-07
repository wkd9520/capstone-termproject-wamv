#!/usr/bin/env bash
# 게이트 옆미끄러짐 잡기 켬 · 끔 번갈아 6 판 (Git Bash) — 가제보 · MATLAB 한 번, 판 사이 순간이동. MATLAB 쪽은 run_gate_sway.m
#   bash tools/gate_sway.sh            (끝나면 가제보를 끈다)
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
OUT=/tmp/p3keep/gsway_$(date +%H%M)
export MSYS_NO_PATHCONV=1
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; mkdir -p ~/tp_tools; cp \"$W/tools/teleport_start.sh\" \"$W/tools/contacts_since.py\" ~/tp_tools/; rm -f /tmp/tp_teleport_marks.txt; sleep 5"
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/gsway_gz.log 2>&1" &
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && bash tools/p3_side.sh $OUT 1200 --k 11" > /dev/null 2>&1 &
wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
printf "run(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'tools', 'run_gate_sway.m'));\n" > "$HERE/results/gsway_run.m"
bash "$HERE/tools/mlrun.sh" results/gsway_run.m results/gate_sway.log 400 | grep -E "EXIT|rror|=====|RTF|  G[1-6]|순서대로|동기|판 [0-9]|잡기"
#  노드 끄기 — 패턴에 [ ] 를 넣어 이 명령을 돌리는 bash 자신은 걸리지 않게. 접촉 기록은 INT 로 (파일을 닫고 끝남)
wsl.exe -d "$TP_DISTRO" -- bash -lc "pkill -INT -f '[r]ec_contacts.py'; pkill -f '[p]3_side.sh'; pkill -f '[r]l_pilot.py'; pkill -f '[p]lacard_judge.py'; pkill -f '[s]earch_color.py'; pkill -f '[c]loud_band_scan.py'; sleep 2" 2>/dev/null
echo "## 접촉 (가제보 시각 10 s 묶음), 순간이동 시각: $(wsl.exe -d "$TP_DISTRO" -- cat /tmp/tp_teleport_marks.txt 2>/dev/null | tr '\n' ' ')"
wsl.exe -d "$TP_DISTRO" -- python3 - "$OUT/contacts.csv" <<'PY'
import csv, sys, collections
c = collections.Counter()
rows = list(csv.reader(open(sys.argv[1])))
for r in rows[1:]:
    try:
        o = (r[2] if 'wamv' in r[1] else r[1]).split('::')[0]
        c[(int(float(r[0]) // 10 * 10), o)] += 1
    except (ValueError, IndexError):
        pass
for (t, n), k in sorted(c.items()):
    print(f'  {t:6d} s  {n}  ×{k}')
if not c:
    print('  접촉 없음')
PY
echo "## 기록 $OUT"
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 3"
wait
