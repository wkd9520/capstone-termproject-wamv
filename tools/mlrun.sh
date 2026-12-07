#!/usr/bin/env bash
# mlrun.sh SCRIPT.m [LOG] [TAIL]  — MATLAB R2024b 로 .m 을 batch 실행하고, cp949/UTF-8 섞인 로그 끝을 읽기 좋게 찍는다
# (Windows Git Bash 용. 프로젝트 루트에서 부른다)
set -u
S="$1"; LOG="${2:-results/mlrun.log}"; N="${3:-60}"
ABS="$(cd "$(dirname "$S")" && pwd -W)/$(basename "$S")"
mkdir -p "$(dirname "$LOG")"
"/c/Program Files/MATLAB/R2024b/bin/matlab.exe" -batch "run('$ABS')" > "$LOG" 2>&1
echo "EXIT=$?"
python -I - "$LOG" "$N" <<'EOF'
import sys
b = open(sys.argv[1], 'rb').read()
out = []
for line in b.split(b'\n'):
    for enc in ('utf-8', 'cp949'):
        try:
            out.append(line.decode(enc)); break
        except UnicodeDecodeError:
            pass
    else:
        out.append(line.decode('utf-8', 'replace'))
sys.stdout.buffer.write('\n'.join(out[-int(sys.argv[2]):]).encode('utf-8'))
EOF
