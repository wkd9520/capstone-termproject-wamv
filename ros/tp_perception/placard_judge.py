#!/usr/bin/env python3
"""placard_judge.py — 지정 표식(색 + 모양)을 카메라에서 찾아 방위 · 고각을 낸다 (P4).

베이를 고르는 것은 Simulink(DockSel) 다. 이 노드는 인지만 한다 (요구조건 C2).
색 · 모양 판정은 강의 제공 TP_vrx_lite/tp_percep.py 의 find_blobs · shape_of 를 그대로 불러 쓴다 (수정 없음).
바다 · 하늘 거르기(띠 · 넓이 · 폭)는 see_placard.py 와 같은 값.

  발행  /tp/dock/placard  geometry_msgs/Point
          x = 0 못 찾음 · 1 색 · 모양 모두 일치 · 2 색만 일치 (그 색 표식이 하나뿐일 때)
          y = 상대방위 [deg] (우현 +)
          z = 고각 [deg] (위 +)  — rl_pilot 도킹 관측의 화면 Y 에 씀

  구독  /tp/dock/target   std_msgs/Int32  10·색 + 모양 (Simulink 설정 블록) — 오면 찾을 표식을 바꾼다

  python3 placard_judge.py --color 초록 --shape 원형 [--rate 5] [--log /tmp/placard.csv] [--quiet-modes 2,3]
  --quiet-modes: 가산 F2 (VLM=1) 에서 vlm_judge.py 가 내는 모드에서는 쉼. 주지 않으면 늘 냄 (기본)
    색 : 빨강 초록 파랑 노랑 주황    모양 : 삼각형 원형 네모   (--color/--shape 는 첫 값)
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32

COURSE = os.path.join(os.path.expanduser(os.environ.get('CAPSTONE_DIR', '~/Capstone-Design')),
                      '1_2026-2학기_강의자료', '60-텀프로젝트', 'TP_vrx_lite')   # 강의 저장소 (run_all.sh 가 CAPSTONE_DIR 를 넘김)
sys.path.insert(0, COURSE)
import tp_percep as tp  # noqa: E402  (강의 제공 — 읽기만)

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
OUT = '/tp/dock/placard'
TARGET = '/tp/dock/target'   # Simulink 설정 블록 → 10·색 + 모양 (COLORS · SHAPES 순서, 1 부터)
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)
COLORS = ['빨강', '초록', '파랑', '노랑', '주황']
SHAPES = ['삼각형', '원형', '네모']


def find_placards(bgr, a):
    """see_placard.py 와 같은 띠 · 거르기로 표식 후보 목록 (cam_view.py 도 이것을 불러 그린다).

    a: min_area · max_frac · max_w_frac · sky_cut · water_cut 을 가진 것 (argparse 결과)
    돌려줌: tp.find_blobs 의 덩어리 + '모양'. 'v' · 'y' 는 전체 화면 좌표
    """
    h, w = bgr.shape[:2]
    v0, v1 = int(h * a.sky_cut), int(h * a.water_cut)
    band = bgr[v0:v1, :]
    band_area = float(band.shape[0] * band.shape[1])
    out = []
    for color in COLORS:
        for b in tp.find_blobs(band, color, a.min_area, top=6):
            if b['면적'] > band_area * a.max_frac or b['w'] > w * a.max_w_frac:
                continue
            b['v'] += v0
            b['y'] += v0
            b['모양'] = tp.shape_of(b)
            out.append(b)
    return out


class PlacardJudge(Node):
    def __init__(self, a):
        super().__init__('tp_placard_judge')
        self.a = a
        self.br = CvBridge()
        self.img = None
        self.k = None
        self.pub = self.create_publisher(Point, OUT, 10)
        self.create_subscription(Image, CAM_IMAGE, lambda m: setattr(self, 'img', m), SENSOR_QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Int32, TARGET, self.on_target, 10)
        self.quiet = {int(x) for x in a.quiet_modes.split(',') if x.strip()}
        self.mode = 0
        if self.quiet:   # 가산 F2 — 그 모드에서는 vlm_judge 가 같은 토픽을 냄
            self.create_subscription(Int32, '/usv/mission/mode', lambda m: setattr(self, 'mode', int(m.data)), 10)
        self.create_timer(1.0 / a.rate, self.tick)
        self.log = None
        if a.log:
            self.f = open(a.log, 'w', newline='')
            self.log = csv.writer(self.f)
            self.log.writerow(['t_wall', 'match', 'bearing_deg', 'elev_deg', 'n_placards', 'seen'])
        self.n = 0

    def on_target(self, m):
        """Simulink 설정 블록의 도킹 목표 (10·색 + 모양, 1 부터). 바뀌면 찾을 표식을 바꾼다."""
        c, s = divmod(int(m.data), 10)
        if not (1 <= c <= len(COLORS) and 1 <= s <= len(SHAPES)):
            return
        if (COLORS[c - 1], SHAPES[s - 1]) != (self.a.color, self.a.shape):
            self.a.color, self.a.shape = COLORS[c - 1], SHAPES[s - 1]
            self.get_logger().info(f'도킹 목표 → {self.a.color} {self.a.shape} (Simulink 설정)')

    def on_info(self, m):
        self.k = (float(m.k[0]), float(m.k[2]), float(m.k[4]), float(m.k[5]))   # fx cx fy cy

    def tick(self):
        if self.img is None or self.k is None or self.mode in self.quiet:
            return
        fx, cx, fy, cy = self.k
        found = find_placards(self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8'), self.a)
        same_color = [b for b in found if b['색'] == self.a.color]
        full = [b for b in same_color if b['모양'] == self.a.shape]
        msg = Point()
        pick = None
        if full:
            pick, msg.x = max(full, key=lambda b: b['면적']), 1.0
        elif len(same_color) == 1 and self.a.allow_color_only:
            pick, msg.x = same_color[0], 2.0
        if pick is not None:
            msg.y = tp.bearing_deg(pick['u'], fx, cx)
            msg.z = math.degrees(math.atan2(cy - pick['v'], fy))
        self.pub.publish(msg)
        self.n += 1
        if self.log:
            seen = ' '.join(f"{b['색']}{b['모양']}@{tp.bearing_deg(b['u'], fx, cx):+.0f}" for b in found)
            self.log.writerow([f'{time.time():.2f}', int(msg.x), f'{msg.y:.2f}', f'{msg.z:.2f}', len(found), seen])
            if self.n % 25 == 0:
                self.f.flush()


def make_parser(need_target=True):
    """인자 — cam_view.py 도 같은 거르기 값을 쓰려고 이것을 부른다."""
    ap = argparse.ArgumentParser()
    ap.add_argument('--color', required=need_target, default='초록', choices=COLORS)
    ap.add_argument('--shape', required=need_target, default='원형', choices=SHAPES)
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--min-area', type=int, default=120)
    ap.add_argument('--max-frac', type=float, default=0.04)
    ap.add_argument('--max-w-frac', type=float, default=0.25)
    ap.add_argument('--sky-cut', type=float, default=0.35)
    ap.add_argument('--water-cut', type=float, default=0.75)
    ap.add_argument('--no-color-only', dest='allow_color_only', action='store_false',
                    help='모양이 안 맞으면 색이 하나뿐이어도 받지 않음')
    ap.add_argument('--log', default='')
    ap.add_argument('--quiet-modes', default='', help='이 Stateflow 모드에서는 내지 않음 (가산 F2: vlm_judge 가 냄, 예 2,3)')
    return ap


def main():
    a = make_parser().parse_args()
    rclpy.init()
    n = PlacardJudge(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if n.log:
            n.f.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
