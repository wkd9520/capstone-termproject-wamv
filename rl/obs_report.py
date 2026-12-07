#!/usr/bin/env python3
"""obs_report.py — rl_pilot 로그(PREFIX.csv · PREFIX_obs0.npy)의 관측 분포 · 행동 요약 (P3).

  python3 obs_report.py PREFIX [PREFIX2 ...]
학습 쪽 비교 기준 (Unity 게이트 씬: 벽 없음, 부표만):
  - 라이다 적중 수는 보이는 부표 수에 비례해 적다 — 실기 실패 때는 70~95 / 101 (벽)
  - 부표 거리/12 는 0 ~ 0.3 범위 (코스 길이 ≈ 3 m)
"""
import csv
import sys

import numpy as np

U_RAYS = 101
d = 88.5 / 50
ANG = np.array([0.0] + sum([[+i * d, -i * d] for i in range(1, 51)], []))   # 우현 +


def report(prefix):
    rows = []
    for r in csv.DictReader(open(prefix + '.csv')):
        try:
            [float(v) for v in r.values()]
            rows.append(r)
        except (TypeError, ValueError):
            pass            # 노드를 끌 때 반만 쓰인 마지막 줄
    print(f'== {prefix}  결정 {len(rows)} 회')
    if not rows:
        return
    f = lambda k: np.array([float(r[k]) for r in rows])
    hits = f('hits')
    print(f'  라이다 적중 / 101 : 중앙 {np.median(hits):.0f}  (최소 {hits.min():.0f} · 최대 {hits.max():.0f})')
    print(f'  최소 거리/12k    : 중앙 {np.median(f("min_frac")):.3f}')
    for nm, i in (('초록', 4), ('빨강', 7)):
        det = f(f'o1_{i}')
        sel = det > 0.5
        if sel.any():
            print(f'  {nm} 검출 {100 * sel.mean():.0f} %  화면X 중앙 {np.median(f(f"o1_{i+1}")[sel]):+.2f}  '
                  f'거리/12k 중앙 {np.median(f(f"o1_{i+2}")[sel]):.3f}')
        else:
            print(f'  {nm} 검출 0 %')
    for k in ('thr_raw', 'str_raw', 'u_cmd', 'w_cmd'):
        v = f(k)
        print(f'  {k:8s} 평균 {v.mean():+.3f}  범위 {v.min():+.3f} ~ {v.max():+.3f}  마지막 {v[-1]:+.3f}')
    try:
        o0 = np.load(prefix + '_obs0.npy')
        hit = o0[:, 0::2] < 0.5
        frac = np.where(hit, o0[:, 1::2], np.nan)
        rate = hit.mean(axis=0)
        order = np.argsort(ANG)
        print('  방위별 적중 (좌 -88° → 우 +88°, 10° 묶음):')
        line = []
        for lo in range(-90, 90, 10):
            m = (ANG >= lo) & (ANG < lo + 10)
            dist = np.nanmedian(frac[:, m]) if np.isfinite(frac[:, m]).any() else np.nan
            line.append(f'{lo:+d}:{100 * rate[m].mean():3.0f}%' + (f'@{dist:.2f}' if np.isfinite(dist) else ''))
        for i in range(0, len(line), 6):
            print('    ' + '  '.join(line[i:i + 6]))
        _ = order
    except FileNotFoundError:
        print('  obs0.npy 없음')


if __name__ == '__main__':
    for p in sys.argv[1:]:
        report(p)
