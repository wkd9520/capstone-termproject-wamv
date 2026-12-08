#!/usr/bin/env bash
# ai_up.sh RUN — 가산 F1 (LLM) · F2 (VLM) 준비. AI=1 bash run_all.sh 일 때만 run_all.sh 가 WSL 에서 부른다.
#   Ollama 서버를 띄우고 (이미 떠 있으면 그대로) 고정한 모델이 있는지 확인, 노드 · 스크립트를 ~/tp_tools 에 둔다.
#   **무엇이 없어도 실패로 끝내지 않는다** — LLM · VLM 이 없으면 Simulink (tp_llm.m) · vlm_judge 가 기존 방식
#   (설정 블록 값 · OpenCV) 으로 돌아가므로 기본 임무는 그대로 돈다. 없는 것은 bash tools/ai/setup_ai.sh 로 받는다.
#   서버를 여기서 띄웠으면 /tmp/tp_ollama.pid 에 적어 stop.sh 가 끈다.
HERE=$(cd "$(dirname "$0")/../.." && pwd)
RUN=${1:-/tmp/tp_run/ai}
mkdir -p "$RUN" ~/tp_tools
source "$HERE/tools/ai/ai_models.sh"
cp "$HERE/tools/ai/llm_mission.py" ~/tp_tools/
OL=${OLLAMA_BIN:-$(command -v ollama 2>/dev/null || echo "$HOME/ollama/bin/ollama")}
up() { curl -s --max-time 2 http://127.0.0.1:11434/api/tags 2>/dev/null; }
if [ -z "$(up)" ]; then
  if [ ! -x "$OL" ]; then
    echo "  [AI] Ollama 없음 ($OL) — LLM · VLM 끔, 기존 방식으로 돎  (받기: bash tools/ai/setup_ai.sh)"
    exit 0
  fi
  setsid nohup "$OL" serve > "$RUN/ollama.log" 2>&1 < /dev/null &
  echo $! > /tmp/tp_ollama.pid
  for i in $(seq 1 20); do [ -n "$(up)" ] && break; sleep 1; done
fi
tags=$(up)
if [ -z "$tags" ]; then
  echo "  [AI] Ollama 서버가 안 뜸 (로그 $RUN/ollama.log) — 기존 방식으로 돎"
  exit 0
fi
for m in "${AI_MODELS[@]}"; do
  name=${m%%=*}; id=${m##*=}
  if echo "$tags" | grep -q "\"name\":\"$name\""; then
    echo "  [AI] 모델 $name 있음 (고정 ID $id — 확인: ollama list)"
  else
    echo "  [AI] 모델 $name 없음 — 그 기능은 기존 방식으로 돎  (받기: bash tools/ai/setup_ai.sh)"
  fi
done
echo "  [AI] 준비 끝 — Simulink 설정 블록에서 'LLM 임무 지시' 를 켜면 출발 전에 지시문을 해석함"
exit 0
