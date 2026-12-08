# ai_models.sh — 가산 F1 · F2 에서 쓰는 Ollama 와 모델 (버전 고정). ai_up.sh · setup_ai.sh 가 source 한다.
#   모델 = 이름=ID (ollama list 의 ID 앞 12 자리, 2026-12-05 받은 것). 받는 쪽에서 ID 가 다르면 setup_ai.sh 가 알린다
OLLAMA_VER=v0.40.21
OLLAMA_URL="https://github.com/ollama/ollama/releases/download/$OLLAMA_VER/ollama-linux-amd64.tar.zst"
AI_MODELS=(
  "qwen2.5:7b=845dbda0ea48"     # F1 LLM 임무 지시 해석 (4.7 GB)
  "qwen2.5vl:7b=5ced39dfa4ba"   # F2 VLM 표식 · 부표 판정 (6.0 GB)
)
