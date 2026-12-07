#!/usr/bin/env python3
"""P0: grab one LaserScan and one PointCloud2, report which layer /scan carries."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class Probe(Node):
    def __init__(self):
        super().__init__('p0_scan_probe')
        self.scan = None
        self.cloud = None
        base = '/wamv/sensors/lidars/lidar_wamv_sensor/'
        self.create_subscription(LaserScan, base + 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, base + 'points', self.on_cloud, qos_profile_sensor_data)

    def on_scan(self, m):
        self.scan = self.scan or m

    def on_cloud(self, m):
        self.cloud = self.cloud or m


def main():
    rclpy.init()
    n = Probe()
    for _ in range(200):
        rclpy.spin_once(n, timeout_sec=0.1)
        if n.scan and n.cloud:
            break
    s, c = n.scan, n.cloud
    if s is None or c is None:
        print('no data', s is None, c is None)
        return
    r = np.array(s.ranges)
    print(f'scan: {len(r)} ranges, finite {np.isfinite(r).sum()}, '
          f'min {np.nanmin(np.where(np.isfinite(r), r, np.nan)):.2f} m')
    pts = np.array([[p[0], p[1], p[2]] for p in point_cloud2.read_points(
        c, field_names=('x', 'y', 'z'), skip_nans=True)])
    print(f'cloud: {c.width}x{c.height} = {c.width * c.height} pts, finite {len(pts)}')
    if len(pts):
        el = np.degrees(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1])))
        layers = np.unique(np.round(el / 2.0) * 2.0)
        print('cloud elevation layers [deg]:', layers.tolist())
        # compare: for each layer, horizontal ranges at azimuth bins vs scan
        az = np.arctan2(pts[:, 1], pts[:, 0])
        rh = np.hypot(np.hypot(pts[:, 0], pts[:, 1]), pts[:, 2])
        idx = np.round((az - s.angle_min) / s.angle_increment).astype(int) % len(r)
        best = None
        for L in layers:
            m = np.abs(el - L) < 1.0
            if m.sum() < 5:
                continue
            d = np.abs(rh[m] - r[idx[m]])
            ok = np.isfinite(d)
            if ok.sum() == 0:
                continue
            err = float(np.median(d[ok]))
            print(f'  layer {L:+5.1f} deg: {m.sum():4d} pts, median |range - scan| = {err:.3f} m')
            if best is None or err < best[1]:
                best = (L, err)
        if best:
            print(f'=> /scan best matches layer {best[0]:+.1f} deg (median diff {best[1]:.3f} m)')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
