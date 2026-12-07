#!/usr/bin/env bash
# P6 — 가제보 한 판 (Git Bash, 기본 장애물부터 start_seg 2 · 처음부터는 OVR="'start_seg', 1"). wp1_dock.sh 와 같은 꼴
#   bash tools/p6_seg.sh [T=200] [AVOID=1] [OVR=""]   AVOID=0 이면 회피 노드를 안 띄우고 지그재그 LOS · OVR 은 tp_run 덮어쓰기 필드 (MATLAB 식) · 끝나면 가제보를 끈다
T=${1:-200}; AVOID=${2:-1}; OVR=${3:-}
HERE=$(cd "$(dirname "$0")/.." && pwd)
source "$(dirname "$0")/tp_env.sh"   # W (저장소 WSL 경로) · VRX (강의 60-텀프로젝트) · TP_DISTRO
OUT=/tmp/p3keep/p6seg_$(date +%H%M)
export MSYS_NO_PATHCONV=1
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; mkdir -p ~/tp_tools; cp \"$W/tools/teleport_start.sh\" ~/tp_tools/; rm -f /tmp/tp_teleport_marks.txt; sleep 5"
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd $VRX/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA && bash run_haeyang.sh lite gui > /tmp/p6seg_gz.log 2>&1" &
wsl.exe -d "$TP_DISTRO" -- bash -lc "cd \"$W\" && AVOID=$AVOID BAG=${BAG:-0} bash tools/p3_side.sh $OUT 900 --k 11" > /dev/null 2>&1 &
S=$!
wsl.exe -d "$TP_DISTRO" -- bash "$W/tools/wait_gz.sh"
printf "p6_T = %s; p6_ovr = struct(%s);
run(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'tools', 'run_p6_seg_vrx.m'));
" "$T" "$OVR" > "$HERE/results/p6seg_run.m"
bash "$HERE/tools/mlrun.sh" results/p6seg_run.m results/p6_seg.log 400 | grep -E "EXIT|rror|=====|RTF|순간이동|모드 전이|  *[0-9.]+ s  [A-Z]|WP 부표|진입|WP2 |장애물|종료|동기|경고|Warn"
#  노드 끄기 — 패턴에 [ ] 를 넣어 이 명령을 돌리는 bash 자신은 걸리지 않게. 접촉 기록은 INT 로 (파일을 닫고 끝남)
wsl.exe -d "$TP_DISTRO" -- bash -lc "pkill -INT -f '[r]ec_contacts.py'; pkill -f '[p]3_side.sh'; pkill -f '[r]l_pilot.py'; pkill -f '[p]lacard_judge.py'; pkill -f '[s]earch_color.py'; pkill -f '[c]loud_band_scan.py'; pkill -f '[o]bs_avoid.py'; pkill -INT -f '[r]os2 bag record'; sleep 3" 2>/dev/null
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
echo "## 회피 노드"
wsl.exe -d "$TP_DISTRO" -- bash -lc "tail -n 6 $OUT/avoid.log 2>/dev/null; ls $OUT 2>/dev/null | tr '\n' ' '"
echo "## 기록 $OUT"
wsl.exe -d "$TP_DISTRO" -- bash -lc "bash $VRX/TP_vrx_lite/stop_vrx.sh >/dev/null 2>&1; sleep 3"
wait
