#!/usr/bin/env python3
"""avoid_view.py — 장애물 회피기가 지금 무엇을 보고 어디로 가려는지 창으로 보여 준다 (사람 눈 확인용, 2026-12-04).

판단 · 지령에는 쓰지 않는다 (보기만). 그리는 값은 obs_avoid.py 가 실제로 계산한 것 (/vfh/debug) 그대로다.
  위에서 내려다본 지도 (북이 위 · 동이 오른쪽), 배를 따라감 (f 키로 장애물 구간 전체 ↔ 따라가기)
  - 배 (선체 4.9 x 2.46 m) · 지나온 자취 · 현재 선수 (파랑 선)
  - 빨강 점   : 지금 라이다 띠 스캔에 찍힌 점
  - 회색 칸   : 격자에 기억한 막힘 칸 (여러 번 찍혀야 막힘)
  - 자홍 선   : 가상 경계선 (진입구 · 종료구만 열림)
  - 배 둘레 고리 (반경 6 m = 막힘으로 보는 거리): 방위마다 막힌 이유 — 빨강 스캔 · 회색 격자 · 자홍 경계, 초록 = 열림
  - 노랑 삼각 : 후보 방향 (열린 골짜기 가운데 · 끝)
  - 초록 굵은 화살표 + 띠 : 고른 방향과 그 방향으로 선체 폭 + 여유 만큼 비어 있는 거리
  - 초록 별   : 지금 목표 (진입 · 열 1 ~ 4 의 열린 끝 · 종료 게이트)
OpenCV 글꼴에 한글이 없어 화면 글은 영문이다.

  python3 avoid_view.py [--rate 5] [--range 14] [--size 800] [--snap /tmp/avoid.png] [--rec /tmp/avoid.mp4]
  창에서 q · Esc 닫기, f 전체/따라가기
  tools/vrx_up.sh 가 가제보와 같이 띄운다 (끄려면 AVOID_VIEW=0 bash tools/vrx_up.sh)
"""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from obs_avoid import unpack_debug  # noqa: E402
from vfh_core import BOUND, GAP_IN, GAP_OUT, HALF_B, Params  # noqa: E402

WIN = 'TP avoid'
MODE_NAME = ['Gate', 'HoldWP1', 'ToDock', 'Dock', 'DockExit', 'ToSearch', 'SearchRed', 'SearchGreen',
             'SearchYellow', 'ToWP2', 'HoldWP2', 'Avoid', 'Finish']   # tp_params mode_name 과 같은 차례
K_NAME = ['ENTRY', 'COL1', 'COL2', 'COL3', 'COL4', 'EXIT GATE', 'BEYOND']
SRC_EN = {'entry': 'entry point', 'map': 'map gap (lidar not yet)', 'lidar': 'lidar-found gap',
          'exit': 'exit gate', 'beyond': 'past exit'}
C_SCAN, C_GRID, C_BOUND, C_FREE = (70, 70, 255), (190, 190, 190), (255, 60, 255), (90, 170, 90)
C_GOAL, C_PICK, C_CAND, C_HEAD = (80, 230, 80), (60, 255, 60), (0, 220, 255), (255, 160, 40)
C_TRAIL = (150, 200, 200)
HULL = np.array([[2.45, 1.23], [2.45, -1.23], [-2.45, -1.23], [-2.45, 1.23]])
TOP = 88                                       # 위 글 띠 높이 [px]


def label(img, txt, x, y, col, scale=0.5, th=1):
    cv2.putText(img, txt, (x + 1, y + 1), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 2, cv2.LINE_AA)
    cv2.putText(img, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


class AvoidView(Node):
    def __init__(self, a):
        super().__init__('tp_avoid_view')
        self.a = a
        self.p = Params()
        self.d = None
        self.t_d = 0.0
        self.mode = 0
        self.trail = []
        self.occ_seen = {}                      # 받은 격자 막힘 칸을 쌓아 둠 — 15 m 밖으로 나간 것도 흐리게 그림
        self.follow = True
        self.closed = False
        self.rec = None
        self.create_subscription(Float32MultiArray, '/vfh/debug', self.on_dbg, 1)
        self.create_subscription(Int32, '/usv/mission/mode', lambda m: setattr(self, 'mode', int(m.data)), 10)
        self.create_timer(1.0 / a.rate, self.tick)
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WIN, a.size, a.size + TOP)

    def on_dbg(self, m):
        d = unpack_debug(m.data)
        if d is None:
            return
        self.d = d
        self.t_d = time.time()
        for q in np.round(d['occ'] / self.p.res).astype(int):
            self.occ_seen[(int(q[0]), int(q[1]))] = 1
        if not self.trail or math.hypot(d['e'] - self.trail[-1][0], d['n'] - self.trail[-1][1]) > 0.2:
            self.trail.append((d['e'], d['n']))
            self.trail = self.trail[-3000:]

    # ---- 좌표: 월드 (동, 북) → 화면 px ----------------------------------------------------
    def frame(self):
        S = self.a.size
        if self.follow and self.d is not None:
            ce, cn, half = self.d['e'], self.d['n'], self.a.range
        else:
            e0, e1, n0, n1 = BOUND
            ce, cn, half = (e0 + e1) / 2, (n0 + n1) / 2, max(e1 - e0, n1 - n0) / 2 + 4
        s = S / (2 * half)
        return ce, cn, s

    def px(self, e, n):
        ce, cn, s = self.f
        S = self.a.size
        return (int(round(S / 2 + (np.asarray(e) - ce) * s)), int(round(TOP + S / 2 - (np.asarray(n) - cn) * s)))

    def pxa(self, P):
        ce, cn, s = self.f
        S = self.a.size
        P = np.asarray(P, np.float64).reshape(-1, 2)
        return np.column_stack([S / 2 + (P[:, 0] - ce) * s, TOP + S / 2 - (P[:, 1] - cn) * s]).round().astype(np.int32)

    def tick(self):
        S = self.a.size
        img = np.full((S + TOP, S, 3), (40, 32, 24), np.uint8)
        self.f = self.frame()
        _, _, s = self.f
        d = self.d if time.time() - self.t_d < 1.0 else None

        #  5 m 눈금 · 경계선
        ce, cn, _ = self.f
        half = S / (2 * s)
        for g in np.arange(math.floor((ce - half) / 5) * 5, ce + half + 5, 5):
            x, _ = self.px(g, cn)
            cv2.line(img, (x, TOP), (x, S + TOP), (60, 52, 44), 1)
        for g in np.arange(math.floor((cn - half) / 5) * 5, cn + half + 5, 5):
            _, y = self.px(ce, g)
            cv2.line(img, (0, y), (S, y), (60, 52, 44), 1)
        e0, e1, n0, n1 = BOUND
        for a_, b_ in (((e0, n0), (e1, n0)), ((e0, n1), (e1, n1)), ((e0, n0), (e0, GAP_OUT[0])), ((e0, GAP_OUT[1]), (e0, n1)),
                       ((e1, n0), (e1, GAP_IN[0])), ((e1, GAP_IN[1]), (e1, n1))):
            cv2.line(img, self.px(*a_), self.px(*b_), C_BOUND, 2, cv2.LINE_AA)

        if len(self.trail) > 1:
            cv2.polylines(img, [self.pxa(self.trail)], False, C_TRAIL, 1, cv2.LINE_AA)

        w = max(1, int(math.ceil(self.p.res * s / 2)))
        if self.occ_seen:                            # 기억 칸 (지금 범위 밖 포함) — 흐리게
            for x, y in self.pxa(np.array(list(self.occ_seen.keys()), np.float64) * self.p.res):
                cv2.rectangle(img, (x - w, y - w), (x + w, y + w), (105, 105, 105), -1)
        if d is not None:
            e, n, yaw = d['e'], d['n'], d['yaw']
            c0 = self.px(e, n)
            #  격자 막힘 칸 (배 둘레 15 m, 지금 회피기가 쓰는 것) · 실시간 스캔 점
            for x, y in self.pxa(d['occ']):
                cv2.rectangle(img, (x - w, y - w), (x + w, y + w), C_GRID, -1)
            for x, y in self.pxa(d['scan']):
                cv2.circle(img, (int(x), int(y)), 2, C_SCAN, -1, cv2.LINE_AA)

            #  고른 방향으로 비어 있는 띠 (폭 = 선체 반폭 + 여유) — 반투명
            r_enl = HALF_B + d['margin']
            L = min(d['free'], 3 * self.a.range)
            hd = d['hd']
            ch, sh = math.cos(hd), math.sin(hd)
            band = [(e - sh * r_enl, n + ch * r_enl), (e + ch * L - sh * r_enl, n + sh * L + ch * r_enl),
                    (e + ch * L + sh * r_enl, n + sh * L - ch * r_enl), (e + sh * r_enl, n - ch * r_enl)]
            ov = img.copy()
            cv2.fillPoly(ov, [self.pxa(band)], (60, 140, 60))
            img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)

            #  막힘 고리 — 반경 d_block, 방위마다 이유 색
            rr = int(round(self.p.d_block * s))
            cv2.circle(img, c0, rr, (90, 90, 90), 1, cv2.LINE_AA)
            nb = len(d['code'])
            bw = 360.0 / max(nb, 1)
            for k, c in enumerate(d['code']):
                a_deg = (k + 0.5) * bw - 180.0
                col = C_SCAN if c & 1 else C_GRID if c & 2 else C_BOUND if c & 4 else C_FREE
                cv2.ellipse(img, c0, (rr, rr), 0, -a_deg - bw / 2, -a_deg + bw / 2, col, 7 if c else 2, cv2.LINE_AA)
            for c in d['cand']:
                q = (e + (self.p.d_block + 0.9) * math.cos(c), n + (self.p.d_block + 0.9) * math.sin(c))
                cv2.drawMarker(img, self.px(*q), C_CAND, cv2.MARKER_TRIANGLE_UP, 12, 2, cv2.LINE_AA)

            #  목표
            g = self.px(*d['goal'])
            kn = K_NAME[d['k']] if 0 <= d['k'] < len(K_NAME) else '?'
            inside = 12 <= g[0] <= S - 12 and TOP + 12 <= g[1] <= S + TOP - 12
            if inside:
                cv2.line(img, c0, g, C_GOAL, 1, cv2.LINE_AA)
                cv2.drawMarker(img, g, C_GOAL, cv2.MARKER_STAR, 22, 2, cv2.LINE_AA)
                label(img, f'GOAL {kn}', g[0] + 10, g[1] - 8, C_GOAL, 0.5)
            else:                                    # 화면 밖 — 가장자리에 방향 화살표
                vx, vy = g[0] - c0[0], g[1] - c0[1]
                t = min((S / 2 - 24) / max(abs(vx), 1e-6), (S / 2 - 24) / max(abs(vy), 1e-6))
                b = (int(c0[0] + vx * t), int(c0[1] + vy * t))
                cv2.line(img, c0, b, C_GOAL, 1, cv2.LINE_AA)
                cv2.arrowedLine(img, (int(c0[0] + vx * t * 0.9), int(c0[1] + vy * t * 0.9)), b, C_GOAL, 3, cv2.LINE_AA, tipLength=0.5)
                dist = math.hypot(d['goal'][0] - d['e'], d['goal'][1] - d['n'])
                label(img, f'GOAL {kn} {dist:.0f} m', min(max(b[0] - 60, 4), S - 150), min(max(b[1] - 10, TOP + 16), S + TOP - 30),
                      C_GOAL, 0.5)

            #  배 · 안전 원 · 선수 · 고른 방향
            cy_, sy_ = math.cos(yaw), math.sin(yaw)
            hull = [(e + x * cy_ - y * sy_, n + x * sy_ + y * cy_) for x, y in HULL]
            cv2.fillPoly(img, [self.pxa(hull)], (120, 60, 20))
            cv2.polylines(img, [self.pxa(hull)], True, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(img, c0, int(round(r_enl * s)), (0, 200, 255), 1, cv2.LINE_AA)
            cv2.line(img, c0, self.px(e + 4 * cy_, n + 4 * sy_), C_HEAD, 2, cv2.LINE_AA)
            cv2.arrowedLine(img, c0, self.px(e + 5.5 * ch, n + 5.5 * sh), C_PICK, 4, cv2.LINE_AA, tipLength=0.25)

        #  축척 막대 · 범례
        x0, y0 = 14, S + TOP - 18
        cv2.line(img, (x0, y0), (x0 + int(5 * s), y0), (255, 255, 255), 2)
        label(img, '5 m', x0 + int(5 * s) + 6, y0 + 5, (255, 255, 255), 0.45)
        lg = [('live scan', C_SCAN), ('grid memory', C_GRID), ('boundary', C_BOUND), ('open bearing', C_FREE),
              ('candidate', C_CAND), ('chosen dir', C_PICK), ('heading', C_HEAD), ('goal', C_GOAL), ('track', C_TRAIL)]
        ov = img.copy()
        cv2.rectangle(ov, (S - 158, TOP + 4), (S - 4, TOP + 12 + 18 * len(lg)), (20, 20, 20), -1)
        img = cv2.addWeighted(ov, 0.6, img, 0.4, 0)
        for i, (t, c) in enumerate(lg):
            yy = TOP + 18 + 18 * i
            cv2.rectangle(img, (S - 150, yy - 9), (S - 138, yy + 1), c, -1)
            label(img, t, S - 132, yy, (230, 230, 230), 0.42)

        #  위 띠 — mode · 켜짐 · 목표 · 속력 · 방향
        m = self.mode
        mname = MODE_NAME[m - 1] if 1 <= m <= len(MODE_NAME) else '-'
        cv2.rectangle(img, (0, 0), (S, TOP), (30, 30, 30), -1)
        if d is None:
            label(img, f'mode {m} {mname}   AVOIDER IDLE (runs in mode 12 Avoid)', 8, 22, (180, 180, 180), 0.55)
            label(img, '[f] whole area / follow   [q] close', 8, 48, (150, 150, 150), 0.45)
        else:
            kn = K_NAME[d['k']] if 0 <= d['k'] < len(K_NAME) else '?'
            bd = 360.0 / max(len(d['code']), 1)
            nblk = [int(round(bd * np.sum((d['code'] & b) > 0))) for b in (1, 2, 4)]
            dif = math.degrees(math.atan2(math.sin(d['hd'] - d['yaw']), math.cos(d['hd'] - d['yaw'])))
            label(img, f'mode {m} {mname}   AVOIDER ON   goal {kn} ({SRC_EN.get(d["src"], d["src"])})', 8, 22,
                  (255, 255, 255), 0.55)
            clr = 'open' if d['free'] >= 98 else f'{d["free"]:.1f} m'
            label(img, f'speed {d["u"]:.2f} / max {d["u_max"]:.2f} m/s    turn {dif:+.0f} deg    clear ahead {clr}', 8, 48,
                  (200, 255, 200), 0.5)
            label(img, f'nearest point {d["dmin"]:.1f} m    blocked bearings: scan {nblk[0]} deg / grid {nblk[1]} deg / '
                       f'boundary {nblk[2]} deg', 8, 74, (200, 220, 255), 0.5)

        if self.a.snap:
            cv2.imwrite(self.a.snap, img)
        if self.a.rec:
            if self.rec is None:
                self.rec = cv2.VideoWriter(self.a.rec, cv2.VideoWriter_fourcc(*'mp4v'), self.a.rate, (S, S + TOP))
            if d is not None:                        # 회피기가 켜진 동안만 녹화
                self.rec.write(img)
        cv2.imshow(WIN, img)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('f'):
            self.follow = not self.follow
        if k in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            self.closed = True

    def close(self):
        if self.rec is not None:
            self.rec.release()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--range', type=float, default=14.0, help='따라가기 화면 반폭 [m]')
    ap.add_argument('--size', type=int, default=800, help='지도 한 변 [px]')
    ap.add_argument('--whole', action='store_true', help='처음부터 장애물 구간 전체 (f 로 바꿈)')
    ap.add_argument('--snap', default='', help='마지막 화면을 이 png 로 계속 덮어씀 (확인용)')
    ap.add_argument('--rec', default='', help='회피기가 켜진 동안 화면을 이 mp4 로 (발표용)')
    a = ap.parse_args()
    rclpy.init()
    n = AvoidView(a)
    n.follow = not a.whole
    try:
        while rclpy.ok() and not n.closed:
            rclpy.spin_once(n, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.close()
        cv2.destroyAllWindows()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
