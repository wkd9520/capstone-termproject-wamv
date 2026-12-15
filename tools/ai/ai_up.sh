#!/usr/bin/env bash
# ai_up.sh RUN — 가산 F1 (LLM) · F2 (VLM) 준비. AI=1 bash run_all.sh 일 때만 run_all.sh 가 WSL 에서 부른다.
#   2026-12-15: 로컬 Ollama 대신 Gemini API — 띄울 서버 · 받을 모델 없음. 스크립트와 키 파일을 ~/tp_tools 에 두고
#   키로 Gemini 에 닿는지 한 번 본다 (tools/ai/gemini.py --check).
#   **무엇이 없어도 실패로 끝내지 않는다** — 키 · 인터넷이 없거나 무료 한도를 넘으면 Simulink (tp_llm.m) 는 설정 블록 값,
#   vlm_judge 는 OpenCV 로 돌아가므로 기본 임무는 그대로 돈다. 키 넣기: bash tools/ai/setup_ai.sh (한 번)
HERE=$(cd "$(dirname "$0")/../.." && pwd)
RUN=${1:-/tmp/tp_run/ai}
mkdir -p "$RUN" ~/tp_tools
cp "$HERE/tools/ai/llm_mission.py" "$HERE/tools/ai/gemini.py" ~/tp_tools/
if [ -f "$HERE/tools/ai/gemini.env" ]; then          # 키 파일 (.gitignore) — 나만 읽게
  install -m 600 "$HERE/tools/ai/gemini.env" ~/tp_tools/gemini.env
fi
msg=$(python3 ~/tp_tools/gemini.py --check 2>&1 | tail -1)
echo "  [AI] $msg"
case "$msg" in
  *닿음*) echo "  [AI] 준비 끝 — 설정 블록 'LLM 임무 지시' 를 켜면 출발 전에 해석 · 베이 판정은 VLM" ;;
  *)      echo "  [AI] LLM 은 설정 블록 값, VLM 은 OpenCV 로 돎  (키 넣기: bash tools/ai/setup_ai.sh)" ;;
esac
exit 0
