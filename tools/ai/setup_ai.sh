#!/usr/bin/env bash
# setup_ai.sh — 가산 F1 (LLM) · F2 (VLM) 을 다시 돌릴 컴퓨터에서 한 번. 기본 임무 (bash run_all.sh) 에는 필요 없음.
#
#   bash tools/ai/setup_ai.sh        Git Bash (Windows) · WSL 터미널 어디서나
#
#   2026-12-15: LLM · VLM 이 Gemini API 라 받을 모델이 없다 (전에는 Ollama + 모델 11 GB). 할 일은 키 하나:
#     1) https://aistudio.google.com/apikey 에서 키를 만든다 (구글 계정, 무료 등급 — 카드 필요 없음)
#     2) tools/ai/gemini.env 를 만들고 한 줄:  GEMINI_API_KEY=받은키
#        (.gitignore 에 있어 저장소에 안 들어감. 키를 채팅 · 저장소 · 스크립트에 쓰지 말 것)
#        모델을 바꾸려면 같은 파일에 GEMINI_MODEL=… (F1) · GEMINI_VLM_MODEL=… (F2)
#   이 스크립트는 키 파일이 있는지 보고, Gemini 에 닿는지 · 쓸 수 있는 모델을 보여 준다.
set -u
source "$(dirname "$0")/../tp_env.sh"
if [ ! -f "$TP_ROOT/tools/ai/gemini.env" ] && [ -z "${GEMINI_API_KEY:-}" ]; then
  echo "키 파일 없음 — tools/ai/gemini.env 에 GEMINI_API_KEY=받은키 한 줄을 넣고 다시 (키: https://aistudio.google.com/apikey)"
  exit 1
fi
tp_sh "cd \"$W\" && python3 tools/ai/gemini.py --check && echo '쓸 수 있는 모델 (Flash 계열):' && python3 tools/ai/gemini.py --models | grep -i flash | head -20"
