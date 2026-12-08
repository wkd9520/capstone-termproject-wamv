#!/usr/bin/env bash
# setup_ai.sh — 가산 F1 (LLM) · F2 (VLM) 을 다시 돌릴 컴퓨터에서 한 번. 기본 임무 (bash run_all.sh) 에는 필요 없음.
#
#   bash tools/ai/setup_ai.sh        Git Bash (Windows) · WSL 터미널 어디서나
#
#   WSL ~/ollama 에 Ollama (버전 고정, sudo 없음) 를 풀고 모델 둘 (약 11 GB) 을 받은 뒤 ID 를 대조한다.
#   NVIDIA GPU (12 GB 권장) 가 없으면 CPU 로도 돌지만 VLM 한 장에 수십 초라 F2 실시간에는 못 씀.
#   이미 있으면 건너뛴다. 받는 것: tools/ai/ai_models.sh (버전 · 모델 ID)
set -u
source "$(dirname "$0")/../tp_env.sh"
tp_sh "cd \"$W\" && source tools/ai/ai_models.sh
set -e
if [ ! -x ~/ollama/bin/ollama ] && ! command -v ollama >/dev/null; then
  echo \"Ollama \$OLLAMA_VER 받는 중 → ~/ollama\"
  mkdir -p ~/ollama
  curl -fL --progress-bar -o /tmp/ollama-linux-amd64.tar.zst \"\$OLLAMA_URL\"
  python3 -c 'import zstandard' 2>/dev/null || pip3 install --user zstandard
  python3 - <<'PY'
import os, tarfile, zstandard
with open('/tmp/ollama-linux-amd64.tar.zst', 'rb') as f:
    with zstandard.ZstdDecompressor().stream_reader(f) as r:
        tarfile.open(fileobj=r, mode='r|').extractall(os.path.expanduser('~/ollama'))
PY
fi
OL=\$(command -v ollama 2>/dev/null || echo ~/ollama/bin/ollama)
\$OL --version 2>&1 | tail -1
started=0
if ! curl -s --max-time 2 http://127.0.0.1:11434/api/tags >/dev/null; then
  setsid nohup \$OL serve > /tmp/ollama_setup.log 2>&1 < /dev/null & started=\$!
  for i in \$(seq 1 20); do curl -s --max-time 2 http://127.0.0.1:11434/api/tags >/dev/null && break; sleep 1; done
fi
for m in \"\${AI_MODELS[@]}\"; do
  name=\${m%%=*}; id=\${m##*=}
  \$OL list | grep -q \"^\$name \" || \$OL pull \"\$name\"
  got=\$(\$OL list | awk -v n=\"\$name\" '\$1==n {print \$2}')
  if [ \"\$got\" = \"\$id\" ]; then echo \"  [ok] \$name \$got\"; else echo \"  [다름] \$name 받은 ID \$got ≠ 고정 \$id — 결과가 보고서와 조금 다를 수 있음\"; fi
done
[ \$started != 0 ] && kill \$started
echo 'AI 준비 끝 — AI=1 bash run_all.sh'"
