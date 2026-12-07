#!/usr/bin/env python3
"""learning_curve.py — ML-Agents TensorBoard 로그에서 학습 곡선을 뽑는다 (F4 가산점 근거, P3).

  python3 learning_curve.py RUN_DIR OUT.png [OUT.csv]
  예) python3 learning_curve.py <ML-Agents results/Gate_v1 폴더> gate_curve.png gate_curve.csv   (학습 로그는 저장소 밖 — Unity 학습 프로젝트)
"""
import csv
import glob
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator  # noqa: E402

TAGS = ['Environment/Cumulative Reward', 'Environment/Episode Length']


def main(run, png, out_csv=None):
    files = sorted(glob.glob(os.path.join(run, '**', 'events.out.tfevents.*'), recursive=True))
    if not files:
        sys.exit(f'이벤트 파일 없음: {run}')
    data = {t: [] for t in TAGS}
    for f in files:
        ea = EventAccumulator(f, size_guidance={'scalars': 0})
        ea.Reload()
        for t in TAGS:
            if t in ea.Tags().get('scalars', []):
                data[t] += [(e.step, e.value) for e in ea.Scalars(t)]
    for t in TAGS:
        data[t].sort()
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for a, t in zip(ax, TAGS):
        if data[t]:
            s, v = zip(*data[t])
            a.plot(s, v, lw=1)
        a.set_ylabel(t.split('/')[-1])
        a.grid(alpha=.3)
    ax[-1].set_xlabel('step')
    ax[0].set_title(os.path.basename(run.rstrip('/')))
    fig.tight_layout()
    fig.savefig(png, dpi=120)
    r = data[TAGS[0]]
    if r:
        print(f'{run}: 이벤트 {len(files)} 개, 보상 점 {len(r)} 개, 마지막 step {r[-1][0]}, '
              f'처음 보상 {r[0][1]:.2f} → 마지막 {r[-1][1]:.2f} (최대 {max(v for _, v in r):.2f})')
    if out_csv:
        with open(out_csv, 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['tag', 'step', 'value'])
            for t in TAGS:
                for s, v in data[t]:
                    w.writerow([t, s, v])


if __name__ == '__main__':
    main(*sys.argv[1:4])
