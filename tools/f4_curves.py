#!/usr/bin/env python3
"""f4_curves.py — 가산 F4 학습 곡선 그림 (게이트 · 도킹 정책). 원자료는 docs/f4/*_curve.csv (rl/learning_curve.py 가 뽑음)

  python tools/f4_curves.py            → docs/f4/learning_curves.png

  게이트  Gate_v1 — 처음부터 PPO + LSTM, 137 만 스텝에서 멈춘 마지막 정책을 씀 (GateNavigation.onnx)
  도킹    1 단계 Docking_scaled_v6 (처음부터 165 만 스텝) → 2 단계 Docking_tol003 (1 단계 마지막에서 이어 학습,
          판정 허용오차를 좁힘) — 쓰는 정책은 2 단계 499,959 스텝 체크포인트 (UGVDocking-499959.onnx)
"""
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
F4 = os.path.join(HERE, 'docs', 'f4')
plt.rcParams['font.family'] = 'Malgun Gothic'
plt.rcParams['axes.unicode_minus'] = False


def load(name, tag='Environment/Cumulative Reward'):
    r = [(int(x['step']), float(x['value'])) for x in csv.DictReader(open(os.path.join(F4, name), encoding='utf-8'))
         if x['tag'] == tag]
    a = np.array(sorted(r))
    return a[:, 0], a[:, 1]


def smooth(y, n=7):
    k = np.ones(n) / n
    p = np.pad(y, (n // 2, n - 1 - n // 2), mode='edge')
    return np.convolve(p, k, mode='valid')


fig, ax = plt.subplots(1, 2, figsize=(12.5, 4.4))
#  게이트
s, y = load('gate_curve.csv')
ax[0].plot(s / 1e6, y, '.', color='#9bb6e0', ms=4, label='에피소드 평균 보상')
ax[0].plot(s / 1e6, smooth(y), '-', color='#1A4FA0', lw=2, label='이동 평균 (7 점)')
ax[0].plot(s[-1] / 1e6, y[-1], '*', color='#C62828', ms=14, label=f'사용한 정책 ({s[-1] / 1e6:.2f} M 스텝)')
ax[0].set_title('게이트 정책 GateNavigation (PPO + LSTM)', fontweight='bold')
ax[0].set_xlabel('학습 스텝 [백만]')
ax[0].set_ylabel('누적 보상')
ax[0].grid(alpha=0.3)
ax[0].legend(loc='lower right', fontsize=9)
#  도킹 — 두 단계를 이어 붙임
s1, y1 = load('dock_pre_curve.csv')
s2, y2 = load('dock_curve.csv')
off = s1[-1]
ax[1].plot(s1 / 1e6, y1, '.', color='#9bb6e0', ms=4)
ax[1].plot(s1 / 1e6, smooth(y1), '-', color='#1A4FA0', lw=2, label='1 단계 Docking_scaled_v6 (처음부터)')
ax[1].plot((s2 + off) / 1e6, y2, '.', color='#f0c27a', ms=4)
ax[1].plot((s2 + off) / 1e6, smooth(y2), '-', color='#B26A00', lw=2, label='2 단계 Docking_tol003 (이어 학습)')
ax[1].axvline(off / 1e6, color='gray', ls=':', lw=1)
dep = off + 499959
yd = np.interp(499959, s2, smooth(y2))
ax[1].plot(dep / 1e6, yd, '*', color='#C62828', ms=14, label='사용한 정책 (2 단계 499,959 스텝)')
ax[1].set_title('도킹 정책 UGVDocking (PPO)', fontweight='bold')
ax[1].set_xlabel('학습 스텝 [백만] (2 단계는 1 단계 뒤에 이어 그림)')
ax[1].set_ylabel('누적 보상')
ax[1].grid(alpha=0.3)
ax[1].legend(loc='lower right', fontsize=9)
fig.suptitle('가산 F4 — 학습 곡선 (Unity ML-Agents, 0.2 m 지상 차량에서 학습 → WAM-V 로 축척 이식)', fontsize=12)
fig.tight_layout()
out = os.path.join(F4, 'learning_curves.png')
fig.savefig(out, dpi=150)
print(out)
print(f'게이트: {s[0]}→{s[-1]} 스텝, 보상 {y[0]:.2f}→{y[-1]:.2f} (최대 {y.max():.2f})')
print(f'도킹 1 단계: {s1[-1]} 스텝, 보상 {y1[0]:.2f}→{y1[-1]:.2f} · 2 단계: {s2[-1]} 스텝, 보상 {y2[0]:.2f}→{y2[-1]:.2f}')
