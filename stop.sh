#!/usr/bin/env bash
# stop.sh — run_all.sh 가 띄운 것을 모두 끈다. gz sim 까지 확실히 (요구조건 8-1 제출물 5)
#
#   bash stop.sh          Git Bash (Windows) · WSL 터미널 어디서나
#
#   순서: 보조 노드 (접촉 기록은 INT 로 파일을 닫게) → 강의 stop_vrx.sh (가제보 · 브리지)
#        → 그래도 남은 gz sim 은 강제로 끈다 → 남은 것이 없는지 확인
#   주의: 아래 WSL 명령 글에 "g z sim" 을 붙여 쓰지 않는다 — 강의 stop_vrx.sh 가 그 글을 가진 이 셸까지 끈다
#   주의: 강의 stop_vrx.sh 처럼 프로세스 이름으로 끈다. 같은 WSL 에 다른 가제보가 떠 있으면 그것도 꺼진다
source "$(dirname "$0")/tools/tp_env.sh"
echo "끄는 중 (보조 노드 → 가제보) ..."
#  패턴의 [ ] — 이 명령을 돌리는 bash 자신이 걸리지 않게
tp_sh "$TP_PRE
pkill -INT -f '[r]ec_contacts.py'; pkill -f '[p]3_side.sh'
for n in rl_pilot placard_judge vlm_judge search_color cloud_band_scan obs_avoid cam_view; do pkill -f \"[\${n:0:1}]\${n:1}.py\"; done
pkill -INT -f '[a]void_view.py'; pkill -f '[r]un_haeyang.sh'; pkill -f '[w]ait_gz.sh'
bash \"$VRX/TP_vrx_lite/stop_vrx.sh\" >/dev/null 2>&1
for i in 1 2 3 4 5; do pgrep -f '[g]z sim' >/dev/null || break; sleep 1; done
if pgrep -f '[g]z sim' >/dev/null; then echo '  가제보 서버가 남아 강제로 끔'; pkill -9 -f '[g]z sim'; pkill -9 -f '[r]uby.*gz'; sleep 1; fi
pkill -f '[p]arameter_bridge' 2>/dev/null
#  가산 AI — run_all.sh (AI=1) 가 띄운 Ollama 서버만 끈다 (따로 띄워 둔 서버는 그대로)
if [ -s /tmp/tp_ollama.pid ]; then kill \$(cat /tmp/tp_ollama.pid) 2>/dev/null; : > /tmp/tp_ollama.pid; echo '  Ollama 서버 끔'; fi
#  남은 것 — 이 셸 (bash -lc …, 노드 이름이 글로 들어 있음) 은 빼고 센다
rest() { pgrep -af '[g]z sim|[p]arameter_bridge|[r]l_pilot|[p]lacard_judge|[s]earch_color|[c]loud_band_scan|[o]bs_avoid|[v]lm_judge|[r]ec_contacts' | grep -v '^[0-9]* bash -lc '; }
left=\$(rest | wc -l)
if [ \"\$left\" = 0 ]; then echo '꺼짐 — 가제보 서버 · 브리지 · 보조 노드 남은 것 없음'; else echo \"남은 프로세스 \$left 개:\"; rest; exit 1; fi"
