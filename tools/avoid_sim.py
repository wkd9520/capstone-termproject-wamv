#!/usr/bin/env python3
"""avoid_sim.py — P6 회피기 (ros/tp_avoid/vfh_core.py) 를 가제보 없이 장애물 구간에서 돌려 본다 (1단계 확인용).

  python tools/avoid_sim.py [--png results/avoid_sim.png] [--margin 1.0] [--umax 0.8] [--start -20,-14,180]

세계 — 강의자료 haeyangnuri.sdf 의 장애물 (차단벽 4 · 돔 9 · 기둥 3 · 진입 / 종료 게이트 부표) 그대로, 월드 ENU.
라이다 — 선체 중심 앞 0.7 m 에서 1° 마다 한 줄, 40 m. 2 m 안은 못 봄 (실제 라이다 사각) · cloud_band_scan 의 자기 선체 상자도 뺌.
배 — 선수각은 지령을 따라 1 차 지연 (최대 15 °/s), 속력도 1 차 지연. 옆 미끄러짐 · 파도 없음 → 가제보보다 쉬운 쪽.
판정 — 선체 사각형 (4.9 × 2.46) 과 장애물 표면 최소 거리 (≤ 0 이면 접촉), 경계 (구간 안에서 선체 모서리가 N −46 ~ −8 밖이면 실격).
"""
import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros', 'tp_avoid'))
from vfh_core import BOUND, Avoider, Params, wrap  # noqa: E402

L2, B2 = 2.45, 1.23
BARRIERS = [(-34.0, -33.5, 1.59174), (-44.0, -20.5, 1.54636), (-54.0, -33.5, 1.59872), (-64.0, -20.5, 1.54985)]
CIRCLES = [(-34.0, -11.0, 0.9), (-44.0, -43.0, 0.9), (-54.0, -11.0, 0.9), (-64.0, -43.0, 0.9), (-31.8, -26.0, 0.9),
           (-31.8, -40.0, 0.9), (-49.0, -44.8, 0.9), (-59.0, -10.2, 0.9), (-67.5, -14.0, 0.9),
           (-39.0, -8.6, 0.7), (-59.0, -45.4, 0.7), (-67.0, -8.6, 0.7),
           (-30.0, -10.0, 0.75), (-30.0, -20.0, 0.75), (-70.0, -34.0, 0.75), (-70.0, -44.0, 0.75)]


def box_segments():
    seg = []
    for e, n, y in BARRIERS:
        c, s = math.cos(y), math.sin(y)
        hx, hy = 11.0, 0.45
        cs = [(e + c * a - s * b, n + s * a + c * b) for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]
        for k in range(4):
            seg.append((cs[k], cs[(k + 1) % 4]))
    return np.array(seg)          # (m, 2, 2)


SEG = box_segments()
CIR = np.array(CIRCLES)


def surface_points(step=0.1):
    pts = []
    for (a, b) in SEG:
        L = math.hypot(*(b - a))
        for t in np.arange(0, 1, step / L):
            pts.append(a + t * (b - a))
    for e, n, r in CIR:
        for t in np.arange(0, 2 * math.pi, step / r):
            pts.append((e + r * math.cos(t), n + r * math.sin(t)))
    return np.array(pts)


SURF = surface_points()


def lidar(pose, p):
    e, n, yaw = pose
    le, ln = e + p.lidar_x * math.cos(yaw), n + p.lidar_x * math.sin(yaw)
    ang = np.radians(np.arange(-180, 180, 1.0)) + 0.5 * math.pi / 180
    a = yaw + ang
    d = np.stack([np.cos(a), np.sin(a)], 1)
    r = np.full(a.size, np.inf)
    # 선분
    p0, p1 = SEG[:, 0], SEG[:, 1]
    v = p1 - p0
    w = p0 - np.array([le, ln])
    den = d[:, 0:1] * v[None, :, 1] - d[:, 1:2] * v[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (w[None, :, 0] * v[None, :, 1] - w[None, :, 1] * v[None, :, 0]) / den
        s = (w[None, :, 0] * d[:, 1:2] - w[None, :, 1] * d[:, 0:1]) / den
    ok = (t > 0) & (s >= 0) & (s <= 1)
    r = np.minimum(r, np.where(ok, t, np.inf).min(1))
    # 원
    oc = CIR[:, :2] - np.array([le, ln])
    tb = d @ oc.T
    c2 = (oc ** 2).sum(1)[None, :] - tb ** 2
    disc = CIR[None, :, 2] ** 2 - c2
    tt = tb - np.sqrt(np.maximum(disc, 0))
    r = np.minimum(r, np.where((disc >= 0) & (tt > 0), tt, np.inf).min(1))
    # 사각 2 m · 자기 선체 상자 · 40 m
    lx, ly = r * np.cos(ang), r * np.sin(ang)
    r[(r < 2.0) | ((np.abs(lx) < 3.0) & (np.abs(ly) < 1.6)) | (r > 40)] = np.inf
    return r, -math.pi + 0.5 * math.pi / 180, math.radians(1.0)


def clearance(e, n, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = SURF[:, 0] - e, SURF[:, 1] - n
    x, y = dx * c + dy * s, -dx * s + dy * c
    ex, ey = np.maximum(np.abs(x) - L2, 0), np.maximum(np.abs(y) - B2, 0)
    inside = (np.abs(x) <= L2) & (np.abs(y) <= B2)
    d = np.where(inside, -1.0, np.hypot(ex, ey))
    return float(d.min())


def corners(e, n, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(e + c * a - s * b, n + s * a + c * b) for a, b in ((L2, B2), (L2, -B2), (-L2, -B2), (-L2, B2))]


def run(a):
    p = Params()
    p.margin, p.u_max = a.margin, a.umax
    av = Avoider(p)
    e, n, yd = [float(v) for v in a.start.split(',')]
    yaw, u, r = math.radians(yd), 0.0, 0.0
    dt, T = 0.05, a.T
    hd, uc = yaw, 0.0
    log, worst, bnd_bad, contacts, t_contact = [], 99.0, False, 0, -9
    t = 0.0
    rng = np.random.default_rng(a.seed)
    while t < T:
        if int(round(t / dt)) % 2 == 0:                    # 10 Hz
            rg, a0, inc = lidar((e, n, yaw), p)
            est = (e + rng.normal(0, a.pos_sd), n + rng.normal(0, a.pos_sd), yaw + rng.normal(0, math.radians(a.yaw_sd)))
            av.add_scan(est, rg, a0, inc)
            hd, uc, info = av.step(est)
        er = wrap(hd - yaw)
        rc = max(-math.radians(a.rmax), min(math.radians(a.rmax), 1.2 * er))
        r += (rc - r) * dt / a.tau_r
        u += (uc - u) * dt / 1.5
        yaw = wrap(yaw + r * dt)
        e += u * math.cos(yaw) * dt
        n += u * math.sin(yaw) * dt
        t += dt
        cl = clearance(e, n, yaw)
        worst = min(worst, cl)
        if cl <= 0 and t - t_contact > 3:
            contacts += 1
            t_contact = t
        if BOUND[0] <= e <= BOUND[1]:
            if any(not (BOUND[2] <= cn <= BOUND[3]) for _, cn in corners(e, n, yaw)):
                bnd_bad = True
        log.append((t, e, n, yaw, hd, uc, u, cl, info['k'], info['goal'][0], info['goal'][1], info['src']))
        if e < -74:
            break
    return av, log, worst, contacts, bnd_bad, t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--png', default='results/avoid_sim.png')
    ap.add_argument('--margin', type=float, default=1.0)
    ap.add_argument('--umax', type=float, default=0.8)
    ap.add_argument('--start', default='-20,-14,180', help='E,N,선수각deg (ENU) — 기본 WP2')
    ap.add_argument('--T', type=float, default=400)
    ap.add_argument('--pos-sd', type=float, default=0.0, help='회피기에 주는 위치 잡음 [m]')
    ap.add_argument('--yaw-sd', type=float, default=0.0, help='회피기에 주는 선수각 잡음 [deg]')
    ap.add_argument('--rmax', type=float, default=15.0, help='배 최대 선회율 [deg/s]')
    ap.add_argument('--tau-r', type=float, default=0.8, help='선회율 지연 [s]')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    av, log, worst, contacts, bnd_bad, t = run(a)
    done = log[-1][1] < -74
    srcs = {}
    for row in log:
        if 1 <= row[8] <= 4:
            srcs.setdefault(row[8], set()).add(row[11])
    print(f'끝 {"통과" if done else "못 지남"} t = {t:.1f} s · 선체 최소 여유 {worst:.2f} m · 접촉 {contacts} 번 · 경계 {"이탈!" if bnd_bad else "안"}')
    for k in sorted(srcs):
        print(f'  열 {k} 목표 출처: {sorted(srcs[k])}')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        L = np.array([row[:8] for row in log], float)
        fig, ax = plt.subplots(1, 2, figsize=(15, 7), gridspec_kw={'width_ratios': [2, 1]})
        A = ax[0]
        A.plot(SURF[:, 0], SURF[:, 1], '.', ms=1, color='k')
        e0, e1, n0, n1 = BOUND
        A.plot([e0, e1, e1, e0, e0], [n0, n0, n1, n1, n0], '--', color='orange', lw=1)
        occ = np.argwhere(av.hit >= av.p.hit_min)
        A.plot(av.p.area[0] + (occ[:, 0] + .5) * av.p.res, av.p.area[2] + (occ[:, 1] + .5) * av.p.res, 's', ms=1, color='tab:red', alpha=.3)
        sc = A.scatter(L[:, 1], L[:, 2], c=L[:, 7], s=3, cmap='viridis', vmin=0, vmax=3)
        for k in range(0, len(L), 60):
            cs = corners(L[k, 1], L[k, 2], L[k, 3]) + [corners(L[k, 1], L[k, 2], L[k, 3])[0]]
            A.plot([c[0] for c in cs], [c[1] for c in cs], color='tab:blue', lw=.6)
        gs = sorted({(row[9], row[10], row[11]) for row in log})
        for ge, gn, s in gs:
            A.plot(ge, gn, 'x', color='m' if s == 'lidar' else 'gray', ms=8)
        A.set_aspect('equal')
        A.set_xlim(-78, -18)
        A.set_ylim(-50, -4)
        A.set_xlabel('동 E [m]')
        A.set_ylabel('북 N [m]')
        A.set_title(f'VFH 회피 오프라인 — 여유 최소 {worst:.2f} m · 접촉 {contacts} · {t:.0f} s (x 목표: 자홍=라이다 · 회색=지도)')
        fig.colorbar(sc, ax=A, label='선체 ↔ 장애물 여유 [m]')
        B = ax[1]
        B.plot(L[:, 0], np.degrees(L[:, 4]), label='지령 선수각')
        B.plot(L[:, 0], np.degrees(L[:, 3]), label='선수각')
        B2_ = B.twinx()
        B2_.plot(L[:, 0], L[:, 6], color='tab:green', label='u')
        B.set_xlabel('t [s]')
        B.set_ylabel('ENU 선수각 [deg]')
        B2_.set_ylabel('u [m/s]')
        B.legend(loc='upper left')
        plt.rcParams['font.family'] = ['Malgun Gothic', 'NanumGothic', 'DejaVu Sans']
        fig.tight_layout()
        os.makedirs(os.path.dirname(a.png) or '.', exist_ok=True)
        fig.savefig(a.png, dpi=110)
        print('그림', a.png)
    except ImportError:
        pass


if __name__ == '__main__':
    import matplotlib
    matplotlib.rcParams['font.family'] = ['Malgun Gothic', 'DejaVu Sans']
    matplotlib.rcParams['axes.unicode_minus'] = False
    main()
