#!/usr/bin/env python3
"""hold_snap.py — WP1 위치유지 (mode 2) · ToDock (3) 마지막 카메라 화면을 png 로 남기고 표식 판정을 붙인다 (WSL, ROS 2 Humble).

  python3 tools/hold_snap.py OUTDIR
  - OUTDIR/hold_m2.png · hold_m3.png : 그 모드의 마지막 프레임 (1 s 마다 덮어씀 → 모드가 끝나면 마지막 것만 남음)
  - OUTDIR/hold_snap.txt : 그때 찾은 표식 (색 · 모양 · 방위) — 지정 도크 표식 파랑 네모 · 초록 원형 · 빨강 삼각형 셋이 다 있나
  2026-12-02 사용자 "WP1 에서 타겟 방향으로 헤딩을 돌려 둘 때 타겟 셋이 다 카메라 안에"
"""
import math
import os
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros', 'tp_perception'))
from placard_judge import CAM_IMAGE, CAM_INFO, find_placards, make_parser  # noqa: E402

DOCK = ('파랑네모', '초록원형', '빨강삼각형')   # 베이 1 · 2 · 3


class Snap(Node):
    def __init__(self, out):
        super().__init__('tp_hold_snap')
        self.out = out
        self.a = make_parser(need_target=False).parse_args([])
        self.br = CvBridge()
        self.mode = 0
        self.k = None
        self.last = {}
        self.create_subscription(Int32, '/usv/mission/mode', lambda m: setattr(self, 'mode', int(m.data)), 10)
        self.create_subscription(CameraInfo, CAM_INFO, lambda m: setattr(self, 'k', (m.k[0], m.k[2])), 10)
        self.create_subscription(Image, CAM_IMAGE, self.on_img, 2)

    def on_img(self, m):
        if self.mode not in (2, 3) or self.k is None:
            return
        now = time.time()
        if now - self.last.get(self.mode, 0) < 1.0:
            return
        self.last[self.mode] = now
        img = self.br.imgmsg_to_cv2(m, desired_encoding='bgr8')
        fx, cx = self.k
        found = find_placards(img, self.a)
        names = [f"{b['색']}{b['모양']}" for b in found]
        seen = ' '.join(f"{b['색']}{b['모양']}@{math.degrees(math.atan2(b['u'] - cx, fx)):+.1f}" for b in found)
        ok = all(d in names for d in DOCK)
        cv2.imwrite(os.path.join(self.out, f'hold_m{self.mode}.png'), img)
        with open(os.path.join(self.out, f'hold_m{self.mode}.txt'), 'w') as f:
            f.write(f'mode {self.mode}  도크 표식 셋 {"다 보임" if ok else "빠짐"}  {seen}\n')


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/hold_snap'
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    n = Snap(out)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
