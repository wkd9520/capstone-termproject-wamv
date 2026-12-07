#!/usr/bin/env python3
"""obs_avoid.py — P6 장애물 회피 지령 노드 (VFH + 격자 기억 + 경계 가상벽 + 벽 끝 찾기). 계산은 vfh_core.py.

파이썬은 **지령까지만** 낸다 (요구조건 C2) — 헤딩 · 속도 PID 와 추력 배분은 Simulink.
9주차 이음새 그대로: Simulink AvoidSeam 이 /vfh/oa_flag 가 서 있고 지령이 0.5 s 안에 새것이면 이 지령을 쓴다.

  구독  /tp/band_scan_level          LaserScan  cloud_band_scan.py 의 수면 위 높이 띠, IMU 롤 · 피치로 수평 보정 (각 + = 좌현)
                                     (보정 안 한 /tp/band_scan 은 배가 숙이면 앞 수면이 벽으로 찍힘 — 가제보 P6 2판)
        /wamv/sensors/gps/gps/fix    NavSatFix  자세 — Simulink 항법과 같은 GPS · IMU (요구조건 3-2)
        /wamv/sensors/imu/imu/data   Imu        선수각 (ENU yaw)
        /usv/mission/mode            Int32      Stateflow 모드 — 12 (Avoid) 일 때만 oa_flag 를 세움
        /tp/avoid/umax               Float64    속력 상한 [m/s] — Simulink 설정 블록 '장애물 구간 속력' (오면 --umax 대신, 2026-12-02)
  발행  /vfh/command   geometry_msgs/Twist  linear.x = 속력 [m/s], angular.z = 선수각 지령 [rad, 월드 ENU yaw]
        /vfh/oa_flag   std_msgs/Bool        회피기가 몰고 있음
        /vfh/debug     std_msgs/Float32MultiArray  그림용 (avoid_view.py) — 자세 · 목표 · 고른 방향 · 출처별 막힌 방위 ·
                       후보 · 실시간 스캔 점 · 격자 막힘 칸. 5 Hz, 켜져 있을 때만. 꼴은 pack_debug (2026-12-04)

  python3 obs_avoid.py [--force] [--margin 1.0] [--umax 1.5] [--pose gps|odom] [--log /tmp/p6/avoid]
    --force  모드와 상관없이 계산 · 발행 (정지 시험). 기록 CSV 는 --log 경로 + .csv, 끝날 때 격자는 .npz
"""
import argparse
import csv
import math
import os
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan, NavSatFix
from std_msgs.msg import Bool, Float32MultiArray, Float64, Int32

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vfh_core import Avoider, Params  # noqa: E402

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
LAT0, LON0 = 35.1862095, 128.5665903          # 월드 원점 (tp_params lat0_tp · lon0_tp)
D_GPS = 0.85                                  # GPS 안테나가 선체 중심 뒤로 [m] (tp_params d_gps)
AVOID_MODE = 12
WGS_A, WGS_E2 = 6378137.0, 6.69437999014e-3
SRC_CODE = {'entry': 0, 'map': 1, 'lidar': 2, 'exit': 3, 'beyond': 4}
DBG_VER, DBG_HEAD = 1, 19
VIEW_R = 15.0                                 # /vfh/debug 에 넣는 격자 막힘 칸 반경 [m]


def pack_debug(ps, hd, u, info, av):
    """/vfh/debug 한 줄 — [머리 19 | 방위 칸마다 막힘 비트 (1 스캔 · 2 격자 · 4 경계) | 후보 방향 | 스캔 점 (동,북) | 격자 칸 (동,북)]."""
    import numpy as np
    blk = info['blk']
    code = blk[0].astype(np.float32) + 2 * blk[1] + 4 * blk[2]
    sp = av.scan_pts
    if len(sp) > 720:
        sp = sp[:: int(math.ceil(len(sp) / 720))]
    occ = av.occ_points(ps[0], ps[1], VIEW_R)
    if len(occ) > 4000:
        occ = occ[:: int(math.ceil(len(occ) / 4000))]
    ge, gn = info['goal']
    head = [DBG_VER, ps[0], ps[1], ps[2], hd, u, ge, gn, info['k'], SRC_CODE.get(info['src'], -1), min(info['free'], 99.0),
            min(info['dmin'], 99.0), info['tg'], av.p.u_max, av.p.margin, len(code), len(info['cand']), len(sp), len(occ)]
    return np.concatenate([np.asarray(head, np.float32), code, np.asarray(info['cand'], np.float32),
                           np.asarray(sp, np.float32).ravel(), np.asarray(occ, np.float32).ravel()]).tolist()


def unpack_debug(d):
    """pack_debug 를 거꾸로 — dict (avoid_view.py 가 씀)."""
    import numpy as np
    d = np.asarray(d, np.float64)
    if len(d) < DBG_HEAD or int(d[0]) != DBG_VER:
        return None
    nb, nc, ns, no = (int(x) for x in d[15:19])
    i = DBG_HEAD
    code = d[i:i + nb].astype(int); i += nb
    cand = d[i:i + nc]; i += nc
    sp = d[i:i + 2 * ns].reshape(-1, 2); i += 2 * ns
    occ = d[i:i + 2 * no].reshape(-1, 2)
    src = {v: k for k, v in SRC_CODE.items()}.get(int(d[9]), '?')
    return dict(e=d[1], n=d[2], yaw=d[3], hd=d[4], u=d[5], goal=(d[6], d[7]), k=int(d[8]), src=src, free=d[10],
                dmin=d[11], tg=d[12], u_max=d[13], margin=d[14], code=code, cand=cand, scan=sp, occ=occ)


def lla_to_en(lat, lon):
    """강의자료 NavGps 와 같은 평면 근사 (WGS84 곡률반경) → (동, 북) [m]."""
    s = math.sin(math.radians(LAT0))
    rn = WGS_A / math.sqrt(1 - WGS_E2 * s * s)
    rm = rn * (1 - WGS_E2) / (1 - WGS_E2 * s * s)
    n = math.radians(lat - LAT0) * rm
    e = math.radians(lon - LON0) * rn * math.cos(math.radians(LAT0))
    return e, n


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ObsAvoid(Node):
    def __init__(self, a):
        super().__init__('tp_obs_avoid')
        self.a = a
        p = Params()
        p.margin, p.u_max = a.margin, a.umax
        self.av = Avoider(p)
        self.mode = 0
        self.gps = self.yaw = self.odom = None
        self.t_scan = self.t_gps = 0.0
        self.scan = None
        self.on = False
        self.last = None
        self.t_jump = 0.0
        self.t_warn = 0.0
        self.t_save = 0.0
        self.pub_cmd = self.create_publisher(Twist, '/vfh/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/vfh/oa_flag', 10)
        self.pub_dbg = self.create_publisher(Float32MultiArray, '/vfh/debug', 1)
        self.n_tick = 0
        self.create_subscription(LaserScan, a.scan, self.on_scan, 10)
        self.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', self.on_gps, SENSOR_QOS)
        self.create_subscription(Imu, '/wamv/sensors/imu/imu/data', self.on_imu, SENSOR_QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_odom, SENSOR_QOS)
        self.create_subscription(Int32, '/usv/mission/mode', self.on_mode, 10)
        self.create_subscription(Float64, '/tp/avoid/umax', self.on_umax, 10)
        self.create_timer(0.1, self.tick)
        self.f = self.log = None
        if a.log:
            os.makedirs(os.path.dirname(a.log) or '.', exist_ok=True)
            self.f = open(a.log + '.csv', 'w', newline='')
            self.log = csv.writer(self.f)
            self.log.writerow(['t_wall', 'mode', 'on', 'e', 'n', 'yaw', 'odom_e', 'odom_n', 'odom_yaw', 'k', 'src', 'goal_e',
                               'goal_n', 'hd', 'u', 'n_valley', 'blocked', 'free', 'dmin',
                               'b_scan', 'b_grid', 'b_bound', 'n_scan'])
        self.get_logger().info(f'회피기 시작 — 여유 {a.margin} m · 속력 상한 {a.umax} m/s · 자세 {a.pose} · 스캔 {a.scan}'
                               + (' · 강제 (모드 무시)' if a.force else ''))

    def on_mode(self, m):
        self.mode = int(m.data)

    def on_umax(self, m):
        u = min(max(float(m.data), 0.3), 2.0)
        if math.isfinite(u) and abs(u - self.av.p.u_max) > 1e-3:
            self.av.p.u_max = u
            self.get_logger().info(f'속력 상한 {u:.2f} m/s (Simulink 설정)')

    def on_gps(self, m):
        if math.isfinite(m.latitude) and math.isfinite(m.longitude):
            self.gps = lla_to_en(m.latitude, m.longitude)
            self.t_gps = time.time()

    def on_imu(self, m):
        self.yaw = quat_yaw(m.orientation)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, quat_yaw(q))

    def on_scan(self, m):
        self.scan = m
        self.t_scan = time.time()

    def pose(self):
        if self.a.pose == 'odom':
            return self.odom
        if self.gps is None or self.yaw is None or time.time() - self.t_gps > 1.0:
            return None
        e, n = self.gps
        return (e + D_GPS * math.cos(self.yaw), n + D_GPS * math.sin(self.yaw), self.yaw)

    def tick(self):
        now = time.time()
        ps = self.pose()
        want = self.a.force or self.mode == AVOID_MODE
        if ps is None or self.scan is None or now - self.t_scan > 0.5 or not want:
            if self.on:
                self.get_logger().info('회피기 꺼짐 (모드 · 자세 · 스캔)')
                self.save_grid()
            if want and now - self.t_warn > 5.0:
                self.t_warn = now
                miss = [k for k, bad in (('GPS', self.gps is None or now - self.t_gps > 1.0), ('IMU', self.yaw is None),
                                         ('odom', self.a.pose == 'odom' and self.odom is None),
                                         ('띠 스캔', self.scan is None or now - self.t_scan > 0.5)) if bad]
                self.get_logger().warn(f'기다리는 중 — 안 들어옴: {", ".join(miss) or "?"}')
            self.on = False
            self.pub_flag.publish(Bool(data=False))
            return
        s = self.scan
        #  자세가 한 번에 1 m 넘게 뛰면 (순간이동 · GPS 튐) 스캔과 자세가 어긋나 엉뚱한 자리에 벽을 쌓는다 → 2 s 쉼
        if self.last is not None and math.hypot(ps[0] - self.last[0], ps[1] - self.last[1]) > 1.0:
            self.t_jump = now
            self.get_logger().info(f'자세가 뜀 ({ps[0]:.1f}, {ps[1]:.1f}) — 2 s 동안 격자에 안 쌓음')
        self.last = ps
        if now - self.t_jump > 2.0:
            self.av.add_scan(ps, s.ranges, s.angle_min, s.angle_increment)
        else:
            self.av.scan_pts = self.av.scan_pts[:0]
        hd, u, info = self.av.step(ps)
        if not self.on:
            self.get_logger().info('회피기 켜짐')
        self.on = True
        tw = Twist()
        tw.linear.x = float(u)
        tw.angular.z = float(hd)
        self.pub_cmd.publish(tw)
        self.pub_flag.publish(Bool(data=True))
        self.n_tick += 1
        if self.n_tick % 2 == 0 and self.pub_dbg.get_subscription_count() > 0:   # 보는 창이 있을 때만 · 5 Hz
            try:                                  # 그림용이 틀려도 지령은 그대로
                self.pub_dbg.publish(Float32MultiArray(data=pack_debug(ps, hd, u, info, self.av)))
            except Exception as ex:  # noqa: BLE001
                if now - self.t_warn > 5.0:
                    self.t_warn = now
                    self.get_logger().warn(f'/vfh/debug 못 냄: {ex}')
        if self.log:
            od = self.odom or (float('nan'),) * 3
            g = info['goal']
            self.log.writerow([f'{now:.2f}', self.mode, 1, f'{ps[0]:.3f}', f'{ps[1]:.3f}', f'{ps[2]:.4f}', f'{od[0]:.3f}',
                               f'{od[1]:.3f}', f'{od[2]:.4f}', info['k'], info['src'], f'{g[0]:.2f}', f'{g[1]:.2f}',
                               f'{hd:.4f}', f'{u:.3f}', info['n_valley'], info['blocked'], f'{info["free"]:.2f}',
                               f'{info["dmin"]:.2f}', info['b_scan'], info['b_grid'], info['b_bound'], info['n_scan']])
            if now - self.t_save > 10.0:          # 격자도 10 s 마다 (끝날 때 못 남기는 경우 대비)
                self.save_grid()

    def save_grid(self):
        self.t_save = time.time()
        if self.f:
            self.f.flush()
        if self.a.log:
            import numpy as np
            np.savez_compressed(self.a.log + '_grid.npz', hit=self.av.hit, free=self.av.free,
                                area=self.av.p.area, res=self.av.p.res)

    def close(self):
        self.save_grid()
        if self.f:
            self.f.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--force', action='store_true', help='모드와 상관없이 계산 · 발행 (정지 시험)')
    ap.add_argument('--margin', type=float, default=1.0, help='목표 여유 — 선체 바깥에서 [m]')
    ap.add_argument('--umax', type=float, default=1.5, help='속력 상한 [m/s] — 첫 값, Simulink 가 /tp/avoid/umax 로 보내면 그 값')
    ap.add_argument('--pose', choices=['gps', 'odom'], default='gps', help='자세 출처 (기본 GPS · IMU = Simulink 항법과 같음)')
    ap.add_argument('--scan', default='/tp/band_scan_level', help='띠 스캔 토픽 (기본 수평 보정)')
    ap.add_argument('--log', default='')
    a = ap.parse_args()
    rclpy.init()
    n = ObsAvoid(a)

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, Exception):   # SIGINT 이면 rclpy 가 ExternalShutdownException
        pass
    finally:
        n.close()
        try:
            n.pub_flag.publish(Bool(data=False))
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
