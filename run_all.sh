#!/usr/bin/env bash
# run_all.sh — 월드 · 배 · 인지 노드를 한 번에 띄운다 (요구조건 8-1 제출물 4)
#
#   bash run_all.sh [SEC=3600]
#     Git Bash (Windows) · WSL 터미널 어디서나 된다. ROS_DOMAIN_ID=7 · GZ_PARTITION=hy1
#     "VRX 준비됨" 이 나오면 MATLAB 에서  >> setup  →  TP_vrx 를 열고 Run
#   끄기: 이 창에서 Ctrl+C  (또는 다른 창에서 bash stop.sh) — 노드 · 가제보 · 브리지를 모두 끈다
#
#   띄우는 것 (WSL)
#     가제보 월드 haeyangnuri + WAM-V   강의 TP_haeyang/run_haeyang.sh lite gui (강의 제공, 수정 없음)
#     ros/tp_perception  cloud_band_scan (라이다 띠 스캔) · placard_judge (도킹 표식) · search_color (탐색 부표 색)
#     ros/tp_avoid       obs_avoid (장애물 회피 — VFH)
#     rl/rl_pilot        게이트 · 도킹 RL 정책 (ONNX) — 지령만 내고 PID · 배분은 Simulink
#     tools/rec_contacts 접촉 기록
#     보기 창 둘          cam_view (카메라 인식) · avoid_view (회피기 지도) — 끄려면 CAM_VIEW=0 · AVOID_VIEW=0
#
#   가산 AI (F1 LLM · F2 VLM): AI=1 bash run_all.sh — 기본은 끔. Gemini API 키 넣기는 bash tools/ai/setup_ai.sh (한 번)
#   가산 음성 (F3): VOICE=1 bash run_all.sh — 음성 인식 서버를 띄움 (임무 지시는 LLM 이 읽으므로 보통 AI=1 VOICE=1).
#     받기는 bash tools/ai/setup_stt.sh (한 번). MATLAB 에서 >> tp_voice 로 'TP 음성' 창
#
#   기록: WSL /tmp/tp_run/<시각>/  (노드 로그 · 접촉 contacts.csv · 판정 csv)
#   설정: TP_WSL_DISTRO (기본 Ubuntu-22.04) · CAPSTONE_DIR (기본 ~/Capstone-Design) — tools/tp_env.sh
set -u
source "$(dirname "$0")/tools/tp_env.sh"
SEC=${1:-3600}
RUN="/tmp/tp_run/$(date +%m%d_%H%M%S)"

echo "== 텀프로젝트 run_all  (저장소 $W · 강의 $VRX · ROS_DOMAIN_ID=$TP_DOMAIN · GZ_PARTITION=$TP_PARTITION)"
tp_sh "$TP_PRE; bash \"$W/tools/preflight.sh\"" || exit 1

stopped=0
stop_all() {
  [ $stopped = 1 ] && return; stopped=1
  trap - INT TERM HUP EXIT
  echo
  bash "$TP_ROOT/stop.sh"
  kill $(jobs -p) 2>/dev/null
  exit 0
}
trap stop_all INT TERM HUP EXIT

#  남은 가제보를 끄고, 순간이동 스크립트를 WSL 홈에 둔다
#  (Simulink Run → tp_init 이 부른다. MATLAB system() 은 한글 · 공백 경로를 못 넘기므로 ~/tp_tools 사본)
tp_sh "$TP_PRE; bash \"$VRX/TP_vrx_lite/stop_vrx.sh\" >/dev/null 2>&1; mkdir -p ~/tp_tools \"$RUN\"; cp \"$W/tools/teleport_start.sh\" \"$W/tools/contacts_since.py\" ~/tp_tools/; sleep 4"

#  가산 F1 · F2 (AI=1 일 때만) — Gemini API 키 확인. 없어도 멈추지 않는다 (Simulink · 노드가 기존 방식으로 돎)
if [ "${AI:-0}" = "1" ]; then
  echo "가산 AI 켬 (AI=1) — LLM · VLM 준비"
  tp_sh "bash \"$W/tools/ai/ai_up.sh\" \"$RUN\""
fi
#  가산 F3 (VOICE=1 일 때만) — 음성 인식 서버. 없어도 멈추지 않는다 (설정 블록 · 재생 버튼은 그대로)
if [ "${VOICE:-0}" = "1" ]; then
  echo "가산 음성 켬 (VOICE=1) — 음성 인식 서버 준비"
  tp_sh "bash \"$W/tools/ai/stt_up.sh\" \"$RUN\""
fi

#  가제보 — NVIDIA GPU 가 보이면 d3d12 로 그 GPU 를 쓴다 (없으면 강의 기본값)
GPU='command -v nvidia-smi >/dev/null && export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA'
tp_sh "$TP_PRE; $GPU; cd \"$VRX/TP_haeyang\" && bash run_haeyang.sh lite gui > \"$RUN/gazebo.log\" 2>&1" &
echo "가제보 띄우는 중 (로그 $RUN/gazebo.log) ..."

#  인지 · 회피 · RL · 접촉 기록 노드 — 라이다 토픽이 나오면 띄우고 배를 풀어 준다 (/vrx/release)
tp_sh "$TP_PRE; cd \"$W\" && VLM=${AI:-0} DOCK_COLOR=${DOCK_COLOR:-초록} DOCK_SHAPE=${DOCK_SHAPE:-원형} bash tools/p3_side.sh \"$RUN\" $SEC --k 11 ${RL_ARGS:-}" > /dev/null 2>&1 &
tp_sh "$TP_PRE; bash \"$W/tools/wait_gz.sh\""

if [ "${CAM_VIEW:-1}" != "0" ]; then
  tp_sh "$TP_PRE; cd \"$W\" && python3 ros/tp_perception/cam_view.py > \"$RUN/cam_view.log\" 2>&1" &
  echo "카메라 인식 창 (TP camera — q 로 닫음)"
fi
if [ "${AVOID_VIEW:-1}" != "0" ]; then
  REC=""; [ -n "${AVOID_REC:-}" ] && REC="--rec ${AVOID_REC}"
  tp_sh "$TP_PRE; cd \"$W\" && python3 ros/tp_avoid/avoid_view.py $REC > \"$RUN/avoid_view.log\" 2>&1" &
  echo "장애물 회피 창 (TP avoid — f 전체/따라가기 · q 닫음)"
fi
echo
echo "VRX 준비됨 (GPS 나옴) — MATLAB 에서  >> setup  →  TP_vrx 열고 Run"
echo "끄려면 이 창에서 Ctrl+C  (또는 bash stop.sh)"
wait
