#!/usr/bin/env bash
# vrx_up.sh — 예전 이름. 이제 저장소 맨 위 run_all.sh 가 같은 일을 한다 (인자 · 환경변수 그대로 넘김)
#   bash tools/vrx_up.sh [SEC]  =  bash run_all.sh [SEC]
exec bash "$(dirname "$0")/../run_all.sh" "$@"
