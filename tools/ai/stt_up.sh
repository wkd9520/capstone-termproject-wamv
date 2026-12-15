#!/usr/bin/env bash
# stt_up.sh RUN — 가산 F3 음성 명령 준비. VOICE=1 bash run_all.sh 일 때만 run_all.sh 가 WSL 에서 부른다.
#   음성 인식 서버 (tools/ai/stt_server.py, faster-whisper) 를 가상환경 ~/tp_venv_stt 로 띄운다 (이미 떠 있으면 그대로).
#   **무엇이 없어도 실패로 끝내지 않는다** — 서버가 없으면 MATLAB 'TP 음성' 창이 "음성 인식 서버 없음" 을 띄우고
#   아무 명령도 내리지 않는다 (설정 블록 · 재생 버튼은 그대로 쓸 수 있음). 받기: bash tools/ai/setup_stt.sh (한 번)
#   띄웠으면 /tmp/tp_stt.pid 에 적어 stop.sh 가 끈다.
#   바꿀 수 있는 값: STT_MODEL (기본 small) · STT_DEVICE (기본 cpu — GPU 는 가제보) · STT_PORT (기본 8765)
HERE=$(cd "$(dirname "$0")/../.." && pwd)
RUN=${1:-/tmp/tp_run/stt}
PORT=${STT_PORT:-8765}
PY=${STT_PY:-$HOME/tp_venv_stt/bin/python}
mkdir -p "$RUN" ~/tp_tools
cp "$HERE/tools/ai/stt_server.py" ~/tp_tools/
up() { curl -s --max-time 2 "http://127.0.0.1:$PORT/health" 2>/dev/null; }
if [ -n "$(up)" ]; then
  echo "  [음성] 인식 서버 이미 떠 있음 (포트 $PORT)"
  exit 0
fi
if [ ! -x "$PY" ] || ! "$PY" -c 'import faster_whisper' 2>/dev/null; then
  echo "  [음성] faster-whisper 없음 ($PY) — 음성 명령 끔  (받기: bash tools/ai/setup_stt.sh)"
  exit 0
fi
setsid nohup "$PY" ~/tp_tools/stt_server.py --port "$PORT" --model "${STT_MODEL:-small}" \
  --device "${STT_DEVICE:-cpu}" > "$RUN/stt.log" 2>&1 < /dev/null &
echo $! > /tmp/tp_stt.pid
for i in $(seq 1 90); do [ -n "$(up)" ] && break; sleep 1; done
if [ -n "$(up)" ]; then
  echo "  [음성] 인식 서버 준비 끝 (포트 $PORT, 모델 ${STT_MODEL:-small}) — MATLAB 에서 >> tp_voice"
else
  echo "  [음성] 인식 서버가 안 뜸 (로그 $RUN/stt.log) — 음성 명령 끔"
fi
exit 0
