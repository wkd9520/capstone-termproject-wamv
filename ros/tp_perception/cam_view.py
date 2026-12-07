#!/usr/bin/env python3
"""cam_view.py — 앞 카메라 화면에 인지 결과를 얹어 창으로 보여 준다 (사람 눈 확인용, 2026-11-30).

판단 · 지령에는 쓰지 않는다 (보기만). 그리는 상자는 판정 노드와 **같은 함수**로 다시 찾은 것이다.
  - 도킹 표식: placard_judge.find_placards (같은 띠 · 거르기)  → 색 + 모양 (TRI · CIR · SQR), 지정 표식은 굵게 TARGET
  - 탐색 부표: search_color 의 색 범위 · 가장 큰 덩어리 규칙   → 빨강 · 초록 · 노랑 상자, 가장 큰 것에 SEARCH
  - 위 띠 글: 현재 mode (Stateflow 이름) · 도킹 목표 · Simulink 가 받는 판정 (/tp/dock/placard · /tp/search/blob)
OpenCV 글꼴에 한글이 없어 화면 글은 영문이다.

  python3 cam_view.py [--rate 5] [--scale 1.5] [--snap /tmp/cam.png]   창에서 q · Esc 로 닫음 (노드도 끝남)
  tools/vrx_up.sh 가 가제보와 같이 띄운다 (끄려면 CAM_VIEW=0 bash tools/vrx_up.sh)
"""
import argparse
import os
import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import placard_judge as pj  # noqa: E402  (표식 찾기 · 거르기 값)
import search_color as sc   # noqa: E402  (탐색 색 범위)

MODE_NAME = ['Gate', 'HoldWP1', 'ToDock', 'Dock', 'DockExit', 'ToSearch', 'SearchRed', 'SearchGreen',
             'SearchYellow', 'ToWP2', 'HoldWP2', 'Avoid', 'Finish']   # tp_params mode_name 과 같은 차례
EN = {'빨강': 'RED', '초록': 'GREEN', '파랑': 'BLUE', '노랑': 'YELLOW', '주황': 'ORANGE',
      '삼각형': 'TRI', '원형': 'CIR', '네모': 'SQR', '모름': '?'}
BGR = {'빨강': (0, 0, 255), '초록': (0, 200, 0), '파랑': (255, 90, 0), '노랑': (0, 220, 255), '주황': (0, 140, 255)}
SEARCH_KO = {1: '빨강', 2: '초록', 3: '노랑'}
WIN = 'TP camera (q: close)'


def largest_box(hsv, ranges, min_area):
    """search_color.largest_blob 과 같은 규칙 (가장 큰 덩어리 하나), 상자까지 돌려줌."""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, sc.KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, sc.KERNEL)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in cnts:
        a = cv2.contourArea(c)
        if a >= min_area and (best is None or a > best[0]):
            best = (a,) + cv2.boundingRect(c)
    return best


def label(img, txt, x, y, col, scale=0.5, th=1):
    cv2.putText(img, txt, (x + 1, y + 1), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th + 2, cv2.LINE_AA)
    cv2.putText(img, txt, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


class CamView(Node):
    def __init__(self, a):
        super().__init__('tp_cam_view')
        self.a = a
        self.pa = pj.make_parser(need_target=False).parse_args([])   # 표식 거르기 기본값 (placard_judge 와 같게)
        self.br = CvBridge()
        self.img = None
        self.k = None
        self.mode = 0
        self.target = (self.pa.color, self.pa.shape)
        self.pl = None
        self.blob = None
        q = pj.SENSOR_QOS
        self.create_subscription(Image, pj.CAM_IMAGE, lambda m: setattr(self, 'img', m), q)
        self.create_subscription(CameraInfo, pj.CAM_INFO, self.on_info, q)
        self.create_subscription(Int32, '/usv/mission/mode', lambda m: setattr(self, 'mode', int(m.data)), 10)
        self.create_subscription(Int32, pj.TARGET, self.on_target, 10)
        self.create_subscription(Point, pj.OUT, lambda m: setattr(self, 'pl', m), 10)
        self.create_subscription(Point, sc.OUT, lambda m: setattr(self, 'blob', m), 10)
        self.create_timer(1.0 / a.rate, self.tick)
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        self.closed = False

    def on_info(self, m):
        self.k = (float(m.k[0]), float(m.k[2]))

    def on_target(self, m):
        c, s = divmod(int(m.data), 10)
        if 1 <= c <= len(pj.COLORS) and 1 <= s <= len(pj.SHAPES):
            self.target = (pj.COLORS[c - 1], pj.SHAPES[s - 1])

    def tick(self):
        if self.img is None:
            if cv2.waitKey(1) & 0xFF in (ord('q'), 27):
                self.closed = True
            return
        bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
        img = bgr.copy()
        h, w = img.shape[:2]
        fx, cx = self.k if self.k else (w / 2.0, w / 2.0)
        brg = lambda u: np.degrees(np.arctan2(u - cx, fx))  # noqa: E731

        #  표식 띠 (이 사이만 표식으로 봄) · 화면 가운데 (방위 0)
        for f in (self.pa.sky_cut, self.pa.water_cut):
            yy = int(h * f)
            for x0 in range(0, w, 16):
                cv2.line(img, (x0, yy), (min(x0 + 8, w), yy), (170, 170, 170), 1)
        cv2.line(img, (w // 2, 0), (w // 2, h), (150, 150, 150), 1)

        #  탐색 부표 — 색마다 가장 큰 덩어리 (search_color 규칙)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        boxes = {}
        for code, (_, ranges) in sc.COLORS.items():
            b = largest_box(hsv, ranges, self.a.search_min_area)
            if b is not None:
                boxes[code] = b
        pick = max(boxes, key=lambda k: boxes[k][0]) if boxes else None
        for code, (area, x, y, bw, bh) in boxes.items():
            ko = SEARCH_KO[code]
            th = 2 if code == pick else 1
            cv2.rectangle(img, (x - 3, y - 3), (x + bw + 3, y + bh + 3), BGR[ko], th, cv2.LINE_4)
            tag = f'{"SEARCH " if code == pick else ""}{EN[ko]} {area:.0f}px'
            label(img, tag, x, y + bh + 16, BGR[ko], 0.45)

        #  도킹 표식 — placard_judge 와 같은 찾기, 지정 표식은 굵게
        for b in pj.find_placards(bgr, self.pa):
            hit = (b['색'], b['모양']) == self.target
            col = BGR.get(b['색'], (255, 255, 255))
            x, y, bw, bh = b['x'], b['y'], b['w'], b['h']
            cv2.rectangle(img, (x, y), (x + bw, y + bh), (255, 255, 255) if hit else col, 3 if hit else 1)
            tag = f'{EN[b["색"]]} {EN.get(b["모양"], "?")} {brg(b["u"]):+.0f}deg'
            label(img, ('TARGET ' if hit else '') + tag, x, max(14, y - 6), (255, 255, 255) if hit else col,
                  0.5 if hit else 0.42, 2 if hit else 1)

        #  위 띠 — mode · 목표 · Simulink 가 받는 판정
        m = self.mode
        mname = MODE_NAME[m - 1] if 1 <= m <= len(MODE_NAME) else '-'
        pl = self.pl
        if pl is None or pl.x < 0.5:
            pls = 'none'
        else:
            pls = f'{"MATCH" if pl.x < 1.5 else "COLOR-ONLY"} {pl.y:+.1f}deg'
        bl = self.blob
        bls = 'none' if bl is None or bl.x < 0.5 else f'{EN[SEARCH_KO.get(int(bl.x), "모름")]} {bl.y:+.1f}deg {bl.z:.0f}px'
        cv2.rectangle(img, (0, 0), (w, 44), (30, 30, 30), -1)
        label(img, f'mode {m} {mname}   dock target: {EN[self.target[0]]} {EN[self.target[1]]}', 8, 18,
              (255, 255, 255), 0.55)
        label(img, f'/tp/dock/placard: {pls}    /tp/search/blob: {bls}', 8, 38, (200, 255, 200), 0.5)

        if self.a.scale != 1.0:
            img = cv2.resize(img, None, fx=self.a.scale, fy=self.a.scale)
        if self.a.snap:
            cv2.imwrite(self.a.snap, img)   # 확인용 — 마지막 화면을 파일로 (덮어씀)
        cv2.imshow(WIN, img)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord('q'), 27) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            self.closed = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--scale', type=float, default=1.5)   # 카메라 640x360 — 창을 키움
    ap.add_argument('--search-min-area', type=float, default=150.0)   # search_color.py --min-area 와 같게
    ap.add_argument('--snap', default='', help='마지막 화면을 이 png 로 계속 덮어씀 (확인용)')
    a = ap.parse_args()
    rclpy.init()
    n = CamView(a)
    try:
        while rclpy.ok() and not n.closed:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
