#!/usr/bin/env python3
"""contacts_since.py [FROM_LINE] — 가장 최근 contacts.csv (/tmp/tp_run/* · /tmp/p3keep/*) 에서 FROM_LINE 줄 뒤의 접촉을 상대별로 센다.

판 여러 개를 한 가제보에서 돌릴 때 MATLAB 이 판마다 부른다 (system() 이 한글 경로를 못 넘겨 ~/tp_tools 에 복사해 둠).
출력 첫 줄: LINES <지금 줄 수>, 다음 줄들: <상대> <개수>
"""
import csv
import glob
import os
import sys

start = int(sys.argv[1]) if len(sys.argv) > 1 else 0
files = sorted(glob.glob('/tmp/tp_run/*/contacts.csv') + glob.glob('/tmp/p3keep/*/contacts.csv'), key=os.path.getmtime)
if not files:
    print('LINES 0')
    sys.exit()
rows = list(csv.reader(open(files[-1])))
print(f'LINES {len(rows)}')
cnt = {}
for r in rows[max(start, 1):]:
    if len(r) < 3:
        continue
    o = (r[2] if 'wamv' in r[1] else r[1]).split('::')[0]
    cnt[o] = cnt.get(o, 0) + 1
for o, n in sorted(cnt.items(), key=lambda kv: -kv[1]):
    print(o, n)
