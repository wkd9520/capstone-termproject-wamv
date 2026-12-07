#!/usr/bin/env python3
"""avoid_replay.py — 가제보 판의 rosbag 을 회피기 (vfh_core) 에 다시 넣어 본다 (WSL, ROS 2 Humble).

  python3 tools/avoid_replay.py BAG_DIR --png OUT_PREFIX [--t 10,20,30] [--margin 1.0]

  - 노드와 같은 차례: 띠 스캔이 올 때 GPS · IMU 자세로 격자에 쌓고 (자세가 1 m 넘게 뛰면 2 s 쉼),
    10 Hz 로 step. mode 12 일 때만 (노드와 같음)
  - 찍는 것: 시각마다 출처별 막힌 칸 (스캔 · 격자 · 경계), 고른 방향, 노드가 실제로 낸 지령과의 차
  - --t 로 준 Avoid 시각 [s] 마다 그림: 배 · 실시간 스캔 점 · 격자 막힘 칸 · 경계 점 · 막힌 방위 · 목표 · 고른 방향
"""
import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros', 'tp_avoid'))
from vfh_core import Avoider, Params  # noqa: E402
from obs_avoid import D_GPS, lla_to_en, quat_yaw  # noqa: E402


def read_bag(path):
    if not os.path.exists(os.path.join(path, 'metadata.yaml')):
        #  녹화가 깔끔히 안 닫혀 metadata.yaml 이 없으면 db3 를 직접 읽는다 (원본은 /tmp 에 복사해서 — 열린 WAL 때문에 I/O 오류)
        import glob
        import shutil
        import sqlite3
        import tempfile
        db = sorted(glob.glob(os.path.join(path, '*.db3')))[0]
        tmp = os.path.join(tempfile.mkdtemp(), 'bag.db3')
        shutil.copy(db, tmp)
        c = sqlite3.connect(tmp)
        types = {i: (nm, ty) for i, nm, ty in c.execute('select id, name, type from topics')}
        out = []
        for tid, ts, data in c.execute('select topic_id, timestamp, data from messages order by timestamp'):
            nm, ty = types[tid]
            out.append((ts * 1e-9, nm, deserialize_message(data, get_message(ty))))
        return out
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'),
            rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    out = []
    while rd.has_next():
        topic, data, t = rd.read_next()
        out.append((t * 1e-9, topic, deserialize_message(data, get_message(types[topic]))))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--png', default='')
    ap.add_argument('--t', default='', help='그림 찍을 Avoid 시각들 [s], 쉼표')
    ap.add_argument('--margin', type=float, default=1.0)
    ap.add_argument('--scan', default='/tp/band_scan_level', help='띠 스캔 토픽 (없으면 /tp/band_scan)')
    ap.add_argument('--every', type=float, default=2.0, help='표 줄 간격 [s]')
    a = ap.parse_args()
    msgs = read_bag(a.bag)
    has_lv = any(tp == a.scan for _, tp, _ in msgs)
    print('스캔 토픽', a.scan if has_lv else '/tp/band_scan')
    p = Params()
    p.margin = a.margin
    av = Avoider(p)
    gps = yaw = None
    mode = 0
    scan = None
    last = None
    t_jump = -1e9
    t_tick = None
    t0 = None
    snaps = [float(x) for x in a.t.split(',') if x]
    cmd = None
    rows = []
    next_print = 0.0
    for t, topic, m in msgs:
        if topic == '/wamv/sensors/gps/gps/fix':
            gps = lla_to_en(m.latitude, m.longitude)
        elif topic == '/wamv/sensors/imu/imu/data':
            yaw = quat_yaw(m.orientation)
        elif topic == '/usv/mission/mode':
            mode = int(m.data)
        elif topic == '/vfh/command':
            cmd = (m.angular.z, m.linear.x)
        elif topic == a.scan or (topic == '/tp/band_scan' and not has_lv):
            scan = m
        if mode != 12 or gps is None or yaw is None or scan is None:
            continue
        if t_tick is not None and t - t_tick < 0.1:
            continue
        t_tick = t
        if t0 is None:
            t0 = t
        ps = (gps[0] + D_GPS * math.cos(yaw), gps[1] + D_GPS * math.sin(yaw), yaw)
        if last is not None and math.hypot(ps[0] - last[0], ps[1] - last[1]) > 1.0:
            t_jump = t
        last = ps
        if t - t_jump > 2.0:
            av.add_scan(ps, scan.ranges, scan.angle_min, scan.angle_increment)
        hd, u, info = av.step(ps)
        ta = t - t0
        rows.append((ta, ps, hd, u, info, cmd))
        if ta >= next_print:
            next_print = ta + a.every
            c = f'{math.degrees(cmd[0]):5.0f}' if cmd else '   - '
            print(f'{ta:6.1f} k{info["k"]} ({ps[0]:6.1f},{ps[1]:6.1f}) yaw{math.degrees(yaw):5.0f} '
                  f'hd{math.degrees(hd):5.0f} (노드 {c}) u{u:.2f} 막힘 {info["blocked"]:3d} = 스캔 {info["b_scan"]:3d} '
                  f'· 격자 {info["b_grid"]:3d} · 경계 {info["b_bound"]:3d}  스캔점 {info["n_scan"]:3d} dmin {info["dmin"]:.1f}')
        for ts in list(snaps):
            if ta >= ts:
                snaps.remove(ts)
                if a.png:
                    snap(av, ps, hd, info, ta, f'{a.png}_{ts:05.1f}.png')
    if a.png and rows:
        track(av, rows, a.png + '_track.png')


def snap(av, ps, hd, info, ta, fn):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    e, n, yaw = ps
    p = av.p
    fig, ax = plt.subplots(figsize=(7, 7))
    g = av.occ_points(e, n, 12)
    if len(g):
        ax.plot(g[:, 0], g[:, 1], 's', ms=3, color='0.4', label='grid occupied')
    s = av.scan_pts
    if len(s):
        ax.plot(s[:, 0], s[:, 1], '.', ms=3, color='tab:red', label='live scan')
    b = av.bpts
    ax.plot(b[:, 0], b[:, 1], '.', ms=1, color='m', label='boundary')
    nb = int(round(360 / p.bin_deg))
    bins = (np.arange(nb) + 0.5) * math.radians(p.bin_deg) - math.pi
    P = [av.scan_pts, av.occ_points(e, n, p.r_hist)]
    for k, col in ((0, 'tab:red'), (1, '0.4')):
        bl = av.hist(P[k], e, n, nb)
        for bb in bins[bl]:
            ax.plot([e, e + (5.5 + 0.3 * k) * math.cos(bb)], [n, n + (5.5 + 0.3 * k) * math.sin(bb)], '-', color=col, lw=0.5, alpha=0.5)
    c, s_ = math.cos(yaw), math.sin(yaw)
    hull = np.array([[2.45, 1.23], [2.45, -1.23], [-2.45, -1.23], [-2.45, 1.23], [2.45, 1.23]])
    ax.plot(e + hull[:, 0] * c - hull[:, 1] * s_, n + hull[:, 0] * s_ + hull[:, 1] * c, 'b-')
    ax.annotate('', (e + 6 * math.cos(hd), n + 6 * math.sin(hd)), (e, n), arrowprops=dict(color='g', width=2))
    ge, gn = info['goal']
    ax.plot(ge, gn, 'g*', ms=14)
    ax.set_xlim(e - 12, e + 12)
    ax.set_ylim(n - 12, n + 12)
    ax.set_aspect('equal')
    ax.grid(True)
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'Avoid t={ta:.1f}s k{info["k"]} blocked {info["blocked"]} (scan {info["b_scan"]} / grid {info["b_grid"]} / bound {info["b_bound"]})')  # 그림 글꼴 때문에 영어
    fig.savefig(fn, dpi=90)
    plt.close(fig)
    print('그림', fn)


def track(av, rows, fn):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 8))
    e0, e1, n0, n1 = av.p.area
    h, f = av.hit, av.free
    occ = (h >= av.p.hit_min) & (h >= av.p.hit_ratio * f)
    ii, jj = np.nonzero(occ)
    ax.plot(e0 + (ii + 0.5) * av.p.res, n0 + (jj + 0.5) * av.p.res, 's', ms=1.5, color='0.4')
    b = av.bpts
    ax.plot(b[:, 0], b[:, 1], '.', ms=1, color='m')
    P = np.array([r[1] for r in rows])
    ax.plot(P[:, 0], P[:, 1], 'b-')
    for r in rows[::50]:
        ax.annotate(f'{r[0]:.0f}', (r[1][0], r[1][1]), fontsize=7)
    ax.set_aspect('equal')
    ax.grid(True)
    fig.savefig(fn, dpi=90)
    plt.close(fig)
    print('그림', fn)


if __name__ == '__main__':
    main()
