#!/usr/bin/env python3
"""f4_table.py — docs/f4/compare_runs.csv (tools/f4_compare.sh) → RL 대 고전 제어 비교표 (마크다운)

  python tools/f4_table.py      → docs/f4/compare.md (판마다 표 + 평균 표)
  유효 판만 셈: 동기 k 0.9 ~ 1.08 (요구조건 판정과 같은 기준)
"""
import csv
import os

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
F4 = os.path.join(HERE, 'docs', 'f4')
rows = list(csv.DictReader(open(os.path.join(F4, 'compare_runs.csv'), encoding='utf-8')))
f = lambda r, k: float(r[k]) if r[k] not in ('', 'NaN', 'nan') else float('nan')
NAME = {'RL': 'RL (게이트 · 도킹 정책)', 'CL': '고전 (LOS 게이트 · 위치제어 도킹)'}

out = ['## 판마다', '',
       '| 방식 | 판 | k | 게이트 | 게이트 끝 [s] | 게이트 부표 최소 여유 [m] | 게이트 중심 어긋남 평균 [m] | 게이트 선회율 RMS [°/s] '
       '| 도킹 | 도킹 시간 [s] | 옆벽 최소 여유 [m] | RL 이 몬 비율 (게이트 / 도킹) | 접촉 |',
       '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for r in rows:
    valid = 0.9 <= f(r, 'k') <= 1.08
    out.append(f"| {r['cfg']} | {r['run']} | {f(r, 'k'):.3f}{'' if valid else ' (무효)'} | {int(f(r, 'gate_n'))}/6 | "
               f"{f(r, 'gate_T'):.1f} | {f(r, 'gate_clear'):.2f} | {f(r, 'gate_off'):.2f} | {f(r, 'gate_yawrate'):.1f} | "
               f"{'성공' if f(r, 'dock_ok') > 0.5 else '실패'} | {f(r, 'dock_T'):.1f} | {f(r, 'dock_margin'):.2f} | "
               f"{f(r, 'gate_rl'):.0f} % / {f(r, 'dock_rl'):.0f} % | {int(f(r, 'contacts'))} |")


def stat(v, fmt):
    v = np.array([x for x in v if np.isfinite(x)])
    if not len(v):
        return '-'
    return (fmt % v.mean()) + (f' ({fmt % v.min()} ~ {fmt % v.max()})' if len(v) > 1 else '')


out += ['', '## 평균 (괄호 = 최소 ~ 최대, 유효 판만)', '',
        '| 항목 | ' + ' | '.join(NAME[c] for c in ('RL', 'CL')) + ' |', '|---|---|---|']
items = [('유효 판 / 전체', None, None), ('게이트 통과', 'gate_n', '%.1f'), ('게이트 구간 시간 [s]', 'gate_T', '%.1f'),
         ('게이트 부표 최소 여유 [m]', 'gate_clear', '%.2f'), ('게이트 중심 어긋남 평균 [m]', 'gate_off', '%.2f'),
         ('게이트 선회율 RMS [°/s]', 'gate_yawrate', '%.1f'), ('도킹 성공', 'dock_ok', None),
         ('도킹 시간 [s]', 'dock_T', '%.1f'), ('도킹 옆벽 최소 여유 [m]', 'dock_margin', '%.2f'), ('접촉 (판 합계)', 'contacts', None)]
for name, k, fmt in items:
    cells = []
    for c in ('RL', 'CL'):
        allr = [r for r in rows if r['cfg'] == c]
        rr = [r for r in allr if 0.9 <= f(r, 'k') <= 1.08]
        if k is None and name.startswith('유효'):
            cells.append(f'{len(rr)} / {len(allr)}')
        elif k == 'dock_ok':
            cells.append(f"{int(sum(f(r, k) > 0.5 for r in rr))} / {len(rr)}")
        elif k == 'contacts':
            cells.append(str(int(sum(f(r, k) for r in rr))))
        else:
            cells.append(stat([f(r, k) for r in rr], fmt))
    out.append(f'| {name} | ' + ' | '.join(cells) + ' |')
open(os.path.join(F4, 'compare.md'), 'w', encoding='utf-8').write('\n'.join(out) + '\n')
print('\n'.join(out))
