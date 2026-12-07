#!/usr/bin/env python3
"""cloud_band_scan.py — 3D 점군에서 수면 위 높이 띠만 잘라 만든 가상 LaserScan (P3 · P6 공용).

P0 확인: /scan 은 3D 라이다의 수평 0° 층 하나라서, 수면 위 약 1.8 m 의 라이다가
차단벽(윗면 1.2 m) · 돔(1.35 m) 위로 지나간다. 그래서 점군에서 높이 띠를 잘라 방위별 최소 거리를 낸다.

  구독  /wamv/sensors/lidars/lidar_wamv_sensor/points   PointCloud2 (라이다 좌표, x 전방 · y 좌현 · z 위)
        /wamv/sensors/imu/imu/data                     Imu  (수평 보정용 롤 · 피치)
  발행  /tp/band_scan                                  LaserScan  (-π ~ π, ROS 규약: 각 + = 좌현) — 라이다 좌표 높이로 자름 (RL 이 쓰는 것, 그대로)
        /tp/band_scan_level                            LaserScan  같은 꼴, 높이를 **수평 좌표**로 자름 (P6 회피기, 2026-12-01)
    수평 보정 까닭 (가제보 P6 2판 rosbag): 달릴 때 피치 ±5° · 롤 ±5.5°. 선수가 3.9° 숙이면 6 m 앞 수면이
    라이다 좌표 z ≈ −1.8 + 6·sin 3.9° = −1.39 로 띠 (≥ −1.4) 에 들어와 배 앞에 원호 벽이 생김 → 진입구를 막음

  python3 cloud_band_scan.py [--z-lo -1.4] [--z-hi 0.2] [--res 1.0] [--r-max 40]
    z 는 라이다 기준 높이 [m]. 기본 -1.4 ~ +0.2 = 수면 위 약 0.4 ~ 2.0 m (수면 반사를 피하려 아래를 0.4 m 띄움)
    --self-x/--self-y 는 자기 선체 점을 지우는 상자 반폭 [m]
"""
import argparse
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

IN = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
OUT = '/tp/band_scan'
OUT_LV = '/tp/band_scan_level'
IMU = '/wamv/sensors/imu/imu/data'
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)


def xyz(msg):
    pts = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    if hasattr(pts, 'dtype') and pts.dtype.names:
        return np.column_stack([pts['x'], pts['y'], pts['z']]).astype(np.float32)
    return np.asarray(list(pts), dtype=np.float32).reshape(-1, 3)


class BandScan(Node):
    def __init__(self, a):
        super().__init__('tp_cloud_band_scan')
        self.a = a
        self.inc = math.radians(a.res)
        self.n = int(round(2 * math.pi / self.inc))
        self.pub = self.create_publisher(LaserScan, OUT, 10)
        self.pub_lv = self.create_publisher(LaserScan, OUT_LV, 10)
        self.g = None          # 수평 좌표의 '위' 방향을 라이다 좌표로 본 것 (회전행렬 셋째 행)
        self.create_subscription(PointCloud2, IN, self.on_cloud, SENSOR_QOS)
        self.create_subscription(Imu, IMU, self.on_imu, SENSOR_QOS)

    def on_imu(self, m):
        q = m.orientation
        #  몸 → 월드 회전행렬의 셋째 행: z_수평 = r20 x + r21 y + r22 z (선수각과 무관, 롤 · 피치만)
        self.g = np.array([2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)],
                          np.float32)

    def scan(self, m, x, y, z, r):
        a = self.a
        ranges = np.full(self.n, np.inf, np.float32)
        keep = (z >= a.z_lo) & (z <= a.z_hi) & (r >= a.r_min) & (r <= a.r_max)
        keep &= ~((np.abs(x) < a.self_x) & (np.abs(y) < a.self_y))
        if keep.any():
            ang = np.arctan2(y[keep], x[keep])
            idx = np.floor((ang + math.pi) / self.inc).astype(int) % self.n
            np.minimum.at(ranges, idx, r[keep])
        s = LaserScan()
        s.header = m.header
        s.angle_min = -math.pi
        s.angle_increment = self.inc
        s.angle_max = -math.pi + (self.n - 1) * self.inc
        s.scan_time = 0.1
        s.range_min = float(a.r_min)
        s.range_max = float(a.r_max)
        s.ranges = ranges.tolist()
        return s

    def on_cloud(self, m):
        p = xyz(m)
        if not p.size:
            p = np.zeros((0, 3), np.float32)
        p = p[np.isfinite(p).all(axis=1)]          # 안 맞은 줄 (inf) — 수평 보정 곱에서 nan 이 나지 않게
        x, y, z = p[:, 0], p[:, 1], p[:, 2]
        r = np.hypot(x, y)
        self.pub.publish(self.scan(m, x, y, z, r))
        if self.g is not None:
            zl = self.g[0] * x + self.g[1] * y + self.g[2] * z      # 수평 좌표 높이 (라이다 원점 기준)
            self.pub_lv.publish(self.scan(m, x, y, zl, r))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--z-lo', type=float, default=-1.4)
    ap.add_argument('--z-hi', type=float, default=0.2)
    ap.add_argument('--res', type=float, default=1.0)
    ap.add_argument('--r-min', type=float, default=0.5)
    ap.add_argument('--r-max', type=float, default=40.0)
    ap.add_argument('--self-x', type=float, default=3.0)
    ap.add_argument('--self-y', type=float, default=1.6)
    a = ap.parse_args()
    rclpy.init()
    n = BandScan(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
