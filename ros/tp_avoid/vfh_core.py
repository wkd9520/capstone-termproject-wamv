"""vfh_core.py — P6 장애물 회피의 계산 부분 (ROS 없음, numpy 만). obs_avoid.py 와 tools/avoid_sim.py 가 같이 쓴다.

사용자 결정 (2026-12-01, Obsidian 「P6 장애물 회피 구상」):
  1 VFH 히스토그램 · 2 월드 격자 기억 · 3 경계선 = 가상 장애물 · 4 라이다로 벽 끝 찾기 (못 찾으면 지도 목표점)
  5 지령 = 헤딩 + 속력 · 속력 상한 0.8 m/s · 목표 여유 1.0 m (선체 바깥에서)

좌표는 모두 월드 ENU — E (동, x) · N (북, y) [m], 선수각 yaw 는 동쪽 0 · 반시계 + [rad].
(Simulink 는 NED. /vfh/command 의 angular.z 는 ENU yaw — 9주차 AvoidSeam 의 EnuToNed 가 바꾼다)

한 번의 계산 (step):
  ① 격자 기억 — 라이다 띠 스캔의 끝점을 '맞음', 그 앞을 '비어 있음' 으로 월드 격자에 쌓는다 (구간 안만).
     라이다는 2 m 안을 못 보므로, 멀리서 본 벽이 가까이 와도 격자에 남아 있다
  ② 목표점 — 진입구 → 차단벽 4 열마다 '열린 끝' → 종료 게이트. 열린 끝은 격자에서 그 열을 따라
     '본 적 있고 비어 있는' 구간 중 양 끝이 막힘(벽 · 돔 · 경계) 으로 닫힌 가장 긴 것의 가운데.
     못 찾으면 지도 목표점 (map_gaps)
  ③ VFH — 배 둘레 bin_deg 칸 막대. 장애물 점 (격자 · 지금 스캔 · 경계 가상벽) 마다 선체 반폭 + 여유
     (r_enl) 로 부풀린 각 ±asin(r_enl / d) 를, d < d_block 이면 막힘. 비어 있는 칸 묶음 = 골짜기
  ④ 방향 — 골짜기마다 후보 (목표가 골짜기 안이면 목표, 넓으면 양 끝에서 edge_deg 안쪽, 좁으면 가운데).
     비용 = 5·|목표와 차| + 2·|선수와 차| + 2·|직전 선택과 차| 가 가장 작은 것 (VFH+ 의 비용)
  ⑤ 속력 — u_max × (고른 방향의 빈 거리 / slow_dist, 0.25 ~ 1) × max(0.3, cos(선수와 차)).
     골짜기가 없으면 (사방이 막힘) 가장 빈 방향으로 u_esc 로 빠져나감
"""
import math

import numpy as np

# ---- 코스 (월드 ENU, 강의자료 haeyangnuri.sdf · 요구조건 3-5) ------------------------------
BOUND = (-70.0, -30.0, -46.0, -8.0)          # 가상경계선 E_min, E_max, N_min, N_max — 이탈 = 실격
GAP_IN = (-21.0, -9.0)                       # 진입구 (E −30) 의 N 구간
GAP_OUT = (-45.0, -33.0)                     # 종료구 (E −70) 의 N 구간
COLS = (-34.0, -44.0, -54.0, -64.0)          # 차단벽 열의 E
MAP_GAPS = (-17.2, -36.8, -17.2, -36.8)      # 지도로 본 열린 끝 가운데 N (벽 끝 ↔ 돔 사이) — 못 찾을 때만
ENTRY = (-33.0, -15.0)                       # 진입 목표 (게이트 안쪽 3 m) — 진입 판정 E −30.5 보다 서쪽이어야 맴돌지 않음
EXIT = (-70.0, -39.0)                        # 종료 게이트 가운데
BEYOND = (-76.0, -39.0)                      # 종료 게이트를 지난 뒤 끌고 갈 점
HALF_B = 1.23                                # 선체 반폭 [m]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def boundary_points(step=0.25):
    """경계 사각형을 점으로 — 진입구 · 종료구만 뚫는다."""
    e0, e1, n0, n1 = BOUND
    pts = []
    for e in np.arange(e0, e1 + 1e-6, step):
        pts += [(e, n0), (e, n1)]
    for n in np.arange(n0, n1 + 1e-6, step):
        if not (GAP_OUT[0] < n < GAP_OUT[1]):
            pts.append((e0, n))
        if not (GAP_IN[0] < n < GAP_IN[1]):
            pts.append((e1, n))
    return np.array(pts, dtype=np.float64)


class Params:
    res = 0.25            # 격자 칸 [m]
    area = (-78.0, -22.0, -50.0, -4.0)   # 격자 범위 E_min, E_max, N_min, N_max (구간 + 여유)
    lidar_x = 0.7         # 라이다가 선체 중심보다 앞 [m] (wamv_term_components.xacro)
    free_max = 15.0       # 안 맞은 줄은 이만큼까지만 '비어 있음' 으로 [m]
    hit_max = 30.0        # 이보다 먼 맞음은 격자에 안 넣음 [m]
    hit_min = 3           # 맞음이 이만큼 쌓여야 막힘 칸 (수면 반사는 몇 번에 그침, 벽은 수십 ~ 수백)
    hit_ratio = 0.008     # 맞음 ÷ 그 칸을 지나간 빈 줄 이 이보다 작으면 막힘 아님 — 수면 반사 칸 0.002 ~ 0.003, 진짜 벽 0.017 이상 (가제보)
    r_near = 2.2          # 라이다에서 이보다 가까운 점은 버림 [m] — 원래 2 m 안은 못 보고, 배가 기울면 바로 옆 수면이 찍힘
                          #   (가제보 정지 시험 2026-12-01: 순간이동 뒤 배 중심 0.7 ~ 1.4 m 에 유령 점 고리 → 사방 막힘)
    margin = 1.0          # 목표 여유 (선체 바깥에서) [m] — 사용자 결정
    d_block = 6.0         # 이 거리 안의 장애물만 막힘으로 [m]
    r_hist = 8.0          # 히스토그램에 넣을 장애물 반경 [m]
    bin_deg = 2.0
    edge_deg = 8.0        # 넓은 골짜기에서 끝으로부터 이만큼 안쪽 [deg]
    wide_deg = 20.0       # 이보다 넓으면 '넓은 골짜기'
    w_goal, w_head, w_prev = 5.0, 2.0, 2.0
    u_max = 0.8           # 속력 상한 [m/s] — 사용자 결정
    slow_dist = 6.0       # 고른 방향의 빈 거리가 이보다 짧으면 속력을 줄임 [m]
    u_esc = 0.25          # 사방이 막혔을 때 빠져나가는 속력 [m/s]
    pass_e = 2.5          # 열을 이만큼 서쪽으로 지나면 다음 목표 [m]
    goal_back = 4.0       # 열 목표점은 열보다 이만큼 서쪽 (열린 끝을 돌아 나간 자리) [m]
    gap_min = 4.0         # 벽 끝 찾기: 이보다 짧은 빈 구간은 통로로 안 봄 [m]
    strip = 0.75          # 벽 끝 찾기: 열 E ± 이만큼을 그 열로 봄 [m]


class Avoider:
    def __init__(self, p=None):
        self.p = p or Params()
        e0, e1, n0, n1 = self.p.area
        self.nx = int(round((e1 - e0) / self.p.res))
        self.ny = int(round((n1 - n0) / self.p.res))
        self.hit = np.zeros((self.nx, self.ny), np.int32)
        self.free = np.zeros((self.nx, self.ny), np.int32)
        self.bpts = boundary_points()
        self.r_enl = HALF_B + self.p.margin
        self.k = 0                 # 목표 번호: 0 진입 · 1~4 열 · 5 종료 게이트 · 6 지나서
        self.prev = None           # 직전 고른 방향
        self.gap_src = [''] * len(COLS)
        self.scan_pts = np.zeros((0, 2))

    # ---- ① 격자 기억 --------------------------------------------------------------
    def cell(self, e, n):
        e0, _, n0, _ = self.p.area
        i = np.floor((e - e0) / self.p.res).astype(int)
        j = np.floor((n - n0) / self.p.res).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return i, j, ok

    def add_scan(self, pose, ranges, angle_min, inc):
        """띠 스캔 (ROS 규약: 각 + = 좌현) 을 월드로 바꿔 격자에 쌓는다. 지금 스캔 점은 따로 남김."""
        p = self.p
        e, n, yaw = pose
        r = np.asarray(ranges, np.float64)
        a = yaw + angle_min + inc * np.arange(r.size)
        le, ln = e + p.lidar_x * math.cos(yaw), n + p.lidar_x * math.sin(yaw)
        near = np.isfinite(r) & (r < p.r_near)
        fin = np.isfinite(r) & (r < p.hit_max) & ~near
        he, hn = le + r[fin] * np.cos(a[fin]), ln + r[fin] * np.sin(a[fin])
        self.scan_pts = np.column_stack([he, hn])
        i, j, ok = self.cell(he, hn)
        np.add.at(self.hit, (i[ok], j[ok]), 1)
        rf = np.where(np.isfinite(r), np.minimum(r - 0.4, p.free_max), p.free_max)
        rf[near] = 0.0                                   # 수면 · 자기 선체 — 그 줄은 아무것도 모름
        steps = np.arange(0.5, p.free_max, p.res)
        m = steps[None, :] < rf[:, None]
        fe = le + steps[None, :] * np.cos(a)[:, None]
        fn = ln + steps[None, :] * np.sin(a)[:, None]
        i, j, ok = self.cell(fe[m], fn[m])
        np.add.at(self.free, (i[ok], j[ok]), 1)

    def occ_points(self, e, n, rad):
        """격자의 막힘 칸 가운데 (boat 반경 rad 안)."""
        p = self.p
        e0, _, n0, _ = p.area
        i0, j0, _ = self.cell(np.array([e - rad]), np.array([n - rad]))
        i1, j1, _ = self.cell(np.array([e + rad]), np.array([n + rad]))
        i0, j0 = max(i0[0], 0), max(j0[0], 0)
        i1, j1 = min(i1[0] + 1, self.nx), min(j1[0] + 1, self.ny)
        if i1 <= i0 or j1 <= j0:
            return np.zeros((0, 2))
        h = self.hit[i0:i1, j0:j1]
        sub = (h >= p.hit_min) & (h >= p.hit_ratio * self.free[i0:i1, j0:j1])
        ii, jj = np.nonzero(sub)
        return np.column_stack([e0 + (ii + i0 + 0.5) * p.res, n0 + (jj + j0 + 0.5) * p.res])

    # ---- ② 목표점 --------------------------------------------------------------
    def find_gap(self, c):
        """열 c 를 따라 '본 적 있고 비어 있는' 구간 중 양 끝이 막힘으로 닫힌 가장 긴 것의 가운데 N."""
        p = self.p
        _, _, n0b, n1b = BOUND
        ns = np.arange(n0b + p.res / 2, n1b, p.res)
        es = np.arange(c - p.strip, c + p.strip + 1e-6, p.res)
        E, N = np.meshgrid(es, ns, indexing='ij')
        i, j, ok = self.cell(E.ravel(), N.ravel())
        hit = np.zeros(E.size, np.int32)
        fr = np.zeros(E.size, np.int32)
        hit[ok] = self.hit[i[ok], j[ok]]
        fr[ok] = self.free[i[ok], j[ok]]
        oc = (hit >= p.hit_min) & (hit >= p.hit_ratio * fr)
        occ = oc.reshape(E.shape).any(axis=0)
        fr = fr.reshape(E.shape).min(axis=0)
        seen = (fr >= 1) & ~occ
        best = None
        k = 0
        while k < ns.size:
            if not seen[k]:
                k += 1
                continue
            s = k
            while k < ns.size and seen[k]:
                k += 1
            lo_ok = s == 0 or occ[s - 1]
            hi_ok = k == ns.size or occ[k]
            ln = (k - s) * p.res
            if lo_ok and hi_ok and ln >= p.gap_min and (best is None or ln > best[0]):
                best = (ln, 0.5 * (ns[s] + ns[k - 1]))
        return None if best is None else best[1]

    def goal(self, e, n):
        p = self.p
        if self.k == 0 and e < BOUND[1] - 0.5:
            self.k = 1
        while 1 <= self.k <= len(COLS) and e < COLS[self.k - 1] - p.pass_e:
            self.k += 1
        if self.k == len(COLS) + 1 and e < EXIT[0] - 0.5:
            self.k += 1
        if self.k == 0:
            return ENTRY, 'entry'
        if self.k <= len(COLS):
            c = COLS[self.k - 1]
            g = self.find_gap(c)
            if g is None:
                self.gap_src[self.k - 1] = self.gap_src[self.k - 1] or ''
                return (c - p.goal_back, MAP_GAPS[self.k - 1]), 'map'
            self.gap_src[self.k - 1] = 'lidar'
            return (c - p.goal_back, g), 'lidar'
        if self.k == len(COLS) + 1:
            return EXIT, 'exit'
        return BEYOND, 'beyond'

    # ---- ③ ④ ⑤ VFH ------------------------------------------------------------
    def step(self, pose):
        """한 번 계산 → (선수각 지령 ENU yaw [rad], 속력 [m/s], 정보 dict)."""
        p = self.p
        e, n, yaw = pose
        (ge, gn), src = self.goal(e, n)
        tg = math.atan2(gn - n, ge - e)
        bp = self.bpts[np.hypot(self.bpts[:, 0] - e, self.bpts[:, 1] - n) < p.r_hist]
        src_pts = [self.scan_pts, self.occ_points(e, n, p.r_hist), bp]      # 실시간 스캔 · 격자 기억 · 경계 가상벽
        P = np.vstack([q for q in src_pts if len(q)]) if any(len(q) for q in src_pts) else np.zeros((0, 2))
        nb = int(round(360 / p.bin_deg))
        blk = [self.hist(q, e, n, nb) for q in src_pts]                    # 출처별 막힘 (진단 · 기록)
        blocked = blk[0] | blk[1] | blk[2]
        dmin = float(np.hypot(P[:, 0] - e, P[:, 1] - n).min()) if len(P) else 99.0
        bins = (np.arange(nb) + 0.5) * math.radians(p.bin_deg) - math.pi
        cand = []
        if blocked.all():
            valleys = []
        elif not blocked.any():
            valleys = [(0, nb)]
            cand = [tg]
        else:
            st = int(np.argmax(blocked))          # 막힌 칸에서 시작해 원을 한 바퀴
            valleys = []
            k = 0
            while k < nb:
                idx = (st + k) % nb
                if blocked[idx]:
                    k += 1
                    continue
                s = k
                while k < nb and not blocked[(st + k) % nb]:
                    k += 1
                valleys.append(((st + s) % nb, k - s))
        ed = math.radians(p.edge_deg)
        for s, w in valleys:
            if w == nb:
                continue
            a0 = bins[s] - math.radians(p.bin_deg) / 2
            wid = w * math.radians(p.bin_deg)
            a1 = a0 + wid
            if wid >= math.radians(p.wide_deg):
                rel = wrap(tg - a0) % (2 * math.pi)
                if ed <= rel <= wid - ed:
                    cand.append(tg)
                cand += [wrap(a0 + ed), wrap(a1 - ed)]
            else:
                cand.append(wrap(a0 + wid / 2))
        if not cand:
            #  사방이 막힘 — 멈추지 않고 가장 빈 방향 (같으면 목표 쪽) 으로 천천히 빠져나간다
            fd = np.array([self.free_dist(P, e, n, b_) for b_ in bins])
            score = fd - 0.5 * np.abs((bins - tg + math.pi) % (2 * math.pi) - math.pi)
            hd = float(bins[int(np.argmax(score))])
            free_d = float(fd.max())
            u = p.u_esc * max(0.0, math.cos(wrap(hd - yaw)))
        else:
            prev = yaw if self.prev is None else self.prev
            cost = [p.w_goal * abs(wrap(c - tg)) + p.w_head * abs(wrap(c - yaw)) + p.w_prev * abs(wrap(c - prev)) for c in cand]
            hd = cand[int(np.argmin(cost))]
            free_d = self.free_dist(P, e, n, hd)
            u = p.u_max * min(1.0, max(0.25, free_d / p.slow_dist)) * max(0.3, math.cos(wrap(hd - yaw)))
        self.prev = hd
        info = dict(goal=(ge, gn), src=src, k=self.k, n_valley=len(valleys), free=free_d, dmin=dmin,
                    blocked=int(blocked.sum()), b_scan=int(blk[0].sum()), b_grid=int(blk[1].sum()), b_bound=int(blk[2].sum()),
                    n_scan=int(len(src_pts[0])),
                    blk=blk, cand=cand, tg=tg)            # 그림용 (avoid_view) — 출처별 막힌 칸 · 후보 방향 · 목표 방위
        return hd, u, info

    def hist(self, P, e, n, nb):
        """점들이 막는 히스토그램 칸 — 선체 반폭 + 여유 만큼 부풀린 원이 가리는 방위."""
        p = self.p
        blocked = np.zeros(nb, bool)
        if not len(P):
            return blocked
        dx, dy = P[:, 0] - e, P[:, 1] - n
        d = np.hypot(dx, dy)
        k = (d > 0.3) & (d < p.d_block)
        if k.any():
            b = np.arctan2(dy[k], dx[k])
            g = np.arcsin(np.minimum(1.0, self.r_enl / d[k]))
            bins = (np.arange(nb) + 0.5) * math.radians(p.bin_deg) - math.pi
            diff = np.abs((bins[None, :] - b[:, None] + math.pi) % (2 * math.pi) - math.pi)
            blocked = (diff <= g[:, None]).any(axis=0)
        return blocked

    def free_dist(self, P, e, n, hd):
        """고른 방향으로 선체 반폭 + 여유 폭의 띠가 처음 막히는 거리."""
        if not len(P):
            return 99.0
        c, s = math.cos(hd), math.sin(hd)
        dx, dy = P[:, 0] - e, P[:, 1] - n
        f = dx * c + dy * s
        l = np.abs(-dx * s + dy * c)
        k = (f > 0) & (l < self.r_enl)
        return float(f[k].min()) if k.any() else 99.0
