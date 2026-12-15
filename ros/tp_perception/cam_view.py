#!/usr/bin/env python3
"""cam_view.py — 앞 카메라 화면에 인지 결과를 얹어 창으로 보여 준다 (사람 눈 확인용, 2026-11-30).

판단 · 지령에는 쓰지 않는다 (보기만). 그리는 상자는 판정 노드와 **같은 함수**로 다시 찾은 것이다.
  - 도킹 표식: placard_judge.find_placards (같은 띠 · 거르기)  → 색 + 모양 (TRI · CIR · SQR), 지정 표식은 굵게 TARGET
  - 탐색 부표: search_color 의 색 범위 · 가장 큰 덩어리 규칙   → 빨강 · 초록 · 노랑 상자, 가장 큰 것에 SEARCH
  - 위 띠 글: 현재 mode (Stateflow 이름) · 도킹 목표 · Simulink 가 받는 판정 (/tp/dock/placard · /tp/search/blob)
  - 가산 F2 VLM (AI=1, vlm_judge 가 /tp/vlm/view 를 낼 때만, 2026-12-08):
      자홍 꺾쇠 상자 = VLM 이 본 표식 (VLM 이 돌려준 bbox 그대로) · 지정 표식은 VLM TARGET
      VLM 에 묻는 동안 표식 띠를 훑는 자홍 세로줄 + 테두리 · 확정하면 초록 테두리와 VLM CONFIRMED
      셋째 줄 = VLM 상태 (모델 · 몇 번째 · 걸린 시간 · 이어 본 수 · OpenCV 대체 여부)
      VLM 이 판정하는 동안 (mode 2 · 3) OpenCV 표식 상자는 가늘게 'cv' 로만 (판정은 VLM 이 냄)
OpenCV 글꼴에 한글이 없어 화면 글은 영문이다.

  python3 cam_view.py [--rate 5] [--scale 1.5] [--snap /tmp/cam.png]   창에서 q · Esc 로 닫음 (노드도 끝남)
  tools/vrx_up.sh 가 가제보와 같이 띄운다 (끄려면 CAM_VIEW=0 bash tools/vrx_up.sh)
"""
import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Imu
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32, String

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
VLM_VIEW = '/tp/vlm/view'   # vlm_judge.VIEW 와 같음
VLM_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
VLM_COL = (255, 0, 255)      # 자홍 — VLM 이 그린 것
VLM_MODES = (2, 3)           # vlm_judge --modes 기본 (HoldWP1 · ToDock)
VLM_HOLD = 8.0               # VLM 상자를 받은 뒤 이만큼 [s] 남김
#  2026-12-15: VLM 상자는 VLM 이 본 2 ~ 8 s 전 화면 자리인데, 그동안 배가 WP1 에서 선수를 돌려 (wp1_aim) 화면이 옆으로
#  흐른다 — 상자가 표식에서 어긋난 채 남아 "버벅이는" 것처럼 보였다 (녹화 판). → 찍을 때 선수각 (vlm_judge 가 yaw_img 로
#  보냄) 과 지금 선수각 (IMU) 의 차만큼 상자를 옮겨 그린다: u' = cx + fx tan(atan((u − cx)/fx) + Δ요). 그래도 남는 어긋남
#  (위치유지 중 옆으로 밀림 · VLM 상자 자체 오차, 가제보에서 20 ~ 50 px) 은 지금 화면의 같은 색 OpenCV 표식에 붙여 없앤다. 보기만
IMU = '/wamv/sensors/imu/imu/data'


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def corner_box(img, x1, y1, x2, y2, col, th=2):
    """꺾쇠 상자 (OpenCV 판정의 네모 상자와 구별)."""
    x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
    L = max(6, int(0.3 * min(x2 - x1, y2 - y1)))
    for (px, py, dx, dy) in ((x1, y1, 1, 1), (x2, y1, -1, 1), (x1, y2, 1, -1), (x2, y2, -1, -1)):
        cv2.line(img, (px, py), (px + dx * L, py), col, th, cv2.LINE_AA)
        cv2.line(img, (px, py), (px, py + dy * L), col, th, cv2.LINE_AA)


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
        self.vlm = None   # vlm_judge 의 마지막 상태 (AI=1 일 때만 옴)
        self.vlm_box = None   # 마지막으로 상자를 낸 상태 (asking 동안에도 앞 상자를 남김)
        self.yaw = None       # 지금 선수각 (ENU 요) — VLM 상자를 지금 화면에 맞춰 옮길 때
        self.vlm_rx = 0.0     # 마지막 VLM 상자를 받은 시각
        self.create_subscription(Imu, IMU, lambda m: setattr(self, 'yaw', quat_yaw(m.orientation)), q)
        self.create_subscription(String, VLM_VIEW, self.on_vlm, VLM_QOS)
        self.create_timer(1.0 / a.rate, self.tick)
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
        self.closed = False

    def on_info(self, m):
        self.k = (float(m.k[0]), float(m.k[2]))

    def on_vlm(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        self.vlm = d
        if 'items' in d:
            self.vlm_box = d
            self.vlm_rx = time.time()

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

        V = self.vlm
        now = time.time()
        vlm_on = V is not None and V.get('state') != 'off' and self.mode in VLM_MODES   # 지금 VLM 이 베이 판정을 냄

        #  탐색 부표 — 색마다 가장 큰 덩어리 (search_color 규칙). VLM 이 베이를 고르는 동안은 안 그림 (표식 색을 부표로 잡아 글이 겹침)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        boxes = {}
        for code, (_, ranges) in ({} if vlm_on else sc.COLORS).items():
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
        cvs = pj.find_placards(bgr, self.pa)
        for b in cvs:
            if vlm_on:      # 판정은 VLM 이 냄 — OpenCV 상자는 참고로만 가늘게
                x, y, bw, bh = b['x'], b['y'], b['w'], b['h']
                cv2.rectangle(img, (x, y), (x + bw, y + bh), (160, 160, 160), 1)
                label(img, 'cv', x + 2, y + 12, (160, 160, 160), 0.35)
                continue
            hit = (b['색'], b['모양']) == self.target
            col = BGR.get(b['색'], (255, 255, 255))
            x, y, bw, bh = b['x'], b['y'], b['w'], b['h']
            cv2.rectangle(img, (x, y), (x + bw, y + bh), (255, 255, 255) if hit else col, 3 if hit else 1)
            tag = f'{EN[b["색"]]} {EN.get(b["모양"], "?")} {brg(b["u"]):+.0f}deg'
            label(img, ('TARGET ' if hit else '') + tag, x, max(14, y - 6), (255, 255, 255) if hit else col,
                  0.5 if hit else 0.42, 2 if hit else 1)

        #  가산 F2 VLM — VLM 이 본 상자 · 묻는 중 훑는 줄 · 확정 테두리
        vtxt = None
        if V is not None:
            st = V.get('state', '-')
            B = self.vlm_box
            if B is not None and now - self.vlm_rx < VLM_HOLD and self.mode in VLM_MODES:
                dy = 0.0                                          # 찍은 뒤 배가 돈 각 [rad] (좌 +)
                if B.get('yaw_img') is not None and self.yaw is not None:
                    dy = math.atan2(math.sin(self.yaw - B['yaw_img']), math.cos(self.yaw - B['yaw_img']))
                mv = lambda u: cx + fx * math.tan(max(-1.4, min(1.4, math.atan2(u - cx, fx) + dy)))  # noqa: E731
                for it in B.get('items', []):
                    x1, y1, x2, y2 = it['box']
                    x1, x2 = mv(x1), mv(x2)
                    #  지금 화면에서 OpenCV 가 찾은 같은 색 표식이 가까이 (120 px) 있으면 그 자리에 맞춰 그림 (선수 보정 뒤 남은 어긋남)
                    near = [c for c in cvs if c['색'] == it['color'] and abs(c['x'] + c['w'] / 2 - (x1 + x2) / 2) < 120]
                    if near:
                        c = min(near, key=lambda c: abs(c['x'] + c['w'] / 2 - (x1 + x2) / 2))
                        x1, y1, x2, y2 = c['x'], c['y'], c['x'] + c['w'], c['y'] + c['h']
                    if x2 < 0 or x1 > w:                          # 화면 밖으로 돌아 나감
                        continue
                    hit = it.get('hit')
                    corner_box(img, x1 - 4, y1 - 4, x2 + 4, y2 + 4, VLM_COL, 3 if hit else 2)
                    label(img, 'VLM TARGET' if hit else 'VLM', int(x1) - 4, int(y1) - 10, VLM_COL,
                          0.48 if hit else 0.42, 2 if hit else 1)
                    label(img, f"{EN.get(it['color'], it['color'])} {EN.get(it['shape'], it['shape'])}",
                          int(x1) - 4, int(y2) + 20, VLM_COL, 0.42, 1)
            if st == 'asking' and self.mode in VLM_MODES:       # 묻는 중 — 표식 띠를 훑는 줄 + 깜빡이는 테두리
                el = now - V.get('t', now)
                y0, y1 = int(h * self.pa.sky_cut), int(h * self.pa.water_cut)
                xs = int((el * 0.8 % 1.0) * w)
                ov = img.copy()
                cv2.rectangle(ov, (max(0, xs - 40), y0), (xs, y1), VLM_COL, -1)
                img = cv2.addWeighted(ov, 0.25, img, 0.75, 0)
                cv2.line(img, (xs, y0), (xs, y1), VLM_COL, 2)
                if int(el * 2) % 2 == 0:
                    cv2.rectangle(img, (2, 46), (w - 3, h - 3), VLM_COL, 3)
                vtxt = f"VLM {V.get('model')}: ANALYZING #{V.get('n')}  {el:.1f}s  (seen {V.get('cnt', 0)}/{V.get('confirm')})"
            elif st == 'confirmed':
                if self.mode in VLM_MODES:
                    cv2.rectangle(img, (2, 46), (w - 3, h - 3), (0, 220, 0), 3)
                vtxt = (f"VLM {V.get('model')}: CONFIRMED {EN.get(V['target'][0])} {EN.get(V['target'][1])} "
                        f"{V.get('bearing'):+.1f}deg  ({V.get('cnt')}/{V.get('confirm')}, {V.get('sec')}s) -> bay pick")
            elif st == 'seen':
                vtxt = (f"VLM {V.get('model')}: #{V.get('n')} {V.get('sec')}s  {len(V.get('items', []))} placards  "
                        f"target {'seen' if V.get('bearing') is not None else 'not seen'} ({V.get('cnt')}/{V.get('confirm')})")
            elif st == 'fallback':
                vtxt = f"VLM {V.get('model')}: no answer ({V.get('err')}) -> OpenCV fallback this frame"
            elif st == 'loading':
                vtxt = f"VLM {V.get('model')}: loading to GPU..."
            elif st == 'ready':
                vtxt = f"VLM {V.get('model')}: ready - picks the bay at WP1 (mode 2-3)"
            elif st == 'off':
                vtxt = f"VLM off ({V.get('err')}) - OpenCV picks the bay"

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
        cv2.rectangle(img, (0, 0), (w, 64 if vtxt else 44), (30, 30, 30), -1)
        label(img, f'mode {m} {mname}   dock target: {EN[self.target[0]]} {EN[self.target[1]]}', 8, 18,
              (255, 255, 255), 0.55)
        src = '  (from VLM)' if vlm_on else ''
        label(img, f'/tp/dock/placard: {pls}{src}    /tp/search/blob: {bls}', 8, 38, (200, 255, 200), 0.5)
        if vtxt:
            label(img, vtxt, 8, 58, VLM_COL if not vtxt.startswith('VLM off') else (0, 140, 255), 0.45)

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
