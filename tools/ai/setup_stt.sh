#!/usr/bin/env bash
# setup_stt.sh — 가산 F3 음성 명령에 쓰는 것 받기 (한 번). WSL (리눅스) 에서:  bash tools/ai/setup_stt.sh
#   가상환경 ~/tp_venv_stt 에 faster-whisper 를 깔고 (요구조건: 딥러닝 패키지는 가상환경에) 위스퍼 모델을 미리 받는다.
#   STT_MODEL (기본 small, 약 0.5 GB) — 받은 모델은 ~/.cache/huggingface 에 남는다
set -e
VENV=${STT_VENV:-$HOME/tp_venv_stt}
FW_VER=1.2.1
[ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q "faster-whisper==$FW_VER"
"$VENV/bin/python" - <<EOF
from faster_whisper import WhisperModel
WhisperModel('${STT_MODEL:-small}', device='cpu', compute_type='int8')
print('위스퍼 모델 ${STT_MODEL:-small} 받음')
EOF
echo "끝 — VOICE=1 bash run_all.sh 로 띄우고 MATLAB 에서 >> tp_voice"
