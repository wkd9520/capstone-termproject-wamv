#!/usr/bin/env bash
# WP1 에서 바로 RL 도킹 — 가제보 베이 1 · 2 · 3 (Git Bash). gate_teleport.sh 와 같은 꼴
#   bash tools/wp1_dock.sh ["1 2 3"]   (끝나면 가제보를 끈다)
BAYS=${1:-1 2 3}
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
OUT=/tmp/p3keep/wp1d_$(date +%H%M)
export MSYS_NO_PATHCONV=1
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; mkdir -p ~/tp_tools; cp \"$W/tools/teleport_start.sh\" ~/tp_tools/; rm -f /tmp/tp_teleport_marks.txt; sleep 5"
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/wp1d_gz.log 2>&1" &
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && bash tools/p3_side.sh $OUT 720 --k 11" > /dev/null 2>&1 &
S=$!
wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
printf "wp1_bays = [%s];\nrun(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'tools', 'run_wp1_dock.m'));\n" "$BAYS" > "$HERE/results/wp1d_run.m"
bash "$HERE/tools/mlrun.sh" results/wp1d_run.m results/wp1_dock.log 400 | grep -E "EXIT|rror|=====|RTF|순서대로|모드 전이|  *[0-9.]+ s  [A-Z]|WP 부표|게이트  |WP1 |베이 안|확정|RL 이|감시|동기|판 [0-9]"
#  노드 끄기 — 패턴에 [ ] 를 넣어 이 명령을 돌리는 bash 자신은 걸리지 않게. 접촉 기록은 INT 로 (파일을 닫고 끝남)
wsl.exe -d "$TP_DISTRO" -- bash -lc "pkill -INT -f '[r]ec_contacts.py'; pkill -f '[p]3_side.sh'; pkill -f '[r]l_pilot.py'; pkill -f '[p]lacard_judge.py'; pkill -f '[s]earch_color.py'; pkill -f '[c]loud_band_scan.py'; sleep 2" 2>/dev/null
echo "## 접촉 (가제보 시각 10 s 묶음, 순간이동 시각: $(wsl.exe -d "$TP_DISTRO" -- cat /tmp/tp_teleport_marks.txt 2>/dev/null | tr '\n' ' '))"
wsl.exe -d "$TP_DISTRO" -- python3 - "$OUT/contacts.csv" <<'PY'
import csv, sys, collections
c = collections.Counter()
rows = list(csv.reader(open(sys.argv[1])))
for r in rows[1:]:
    try:
        c[(int(float(r[0]) // 10 * 10), '/'.join(r[1:3]))] += 1
    except ValueError:
        pass
print('  헤더:', rows[0] if rows else '-')
for (t, n), k in sorted(c.items()):
    print(f'  {t:6d} s  {n}  ×{k}')
if not c:
    print('  접촉 없음')
PY
echo "## 기록 $OUT"
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 3"
wait
