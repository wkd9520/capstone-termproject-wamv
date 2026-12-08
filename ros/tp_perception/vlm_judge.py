#!/usr/bin/env python3
"""vlm_judge.py — 가산 F2: 도킹 표식을 VLM (Ollama qwen2.5vl) 으로 판정해 베이를 고르는 순간에 쓴다.

placard_judge.py (OpenCV) 와 **같은 토픽 · 같은 꼴**로 낸다 — Simulink (DockSel) 는 바뀌지 않는다.
베이를 고르는 모드 (기본 2 HoldWP1 · 3 ToDock) 에서만 이 노드가 내고, 그동안 placard_judge 는
--quiet-modes 2,3 으로 쉰다. RL 도킹 (4) 의 5 Hz 관측은 OpenCV 그대로 (VLM 은 한 장에 1 ~ 3 s).

  발행  /tp/dock/placard  geometry_msgs/Point   (placard_judge 와 같음)
          x = 0 못 찾음 · 1 색 · 모양 일치 (VLM 이 같은 표식을 --confirm 번 이어서 봤을 때)
          y = 상대방위 [deg] (우현 +) · z = 고각 [deg]
  구독  카메라 · camera_info · /usv/mission/mode (Int32) · /tp/dock/target (Int32, 10·색 + 모양)
  보기  /tp/vlm/view  std_msgs/String (JSON) — 상태 (loading · ready · asking · seen · confirmed · fallback · off) ·
        VLM 이 그린 상자 (원 화면 픽셀) · 걸린 시간. cam_view 가 카메라 창에 VLM 상자로 겹쳐 그린다 (보기만, 2026-12-08)

  안전: VLM 이 --timeout 초 안에 답하지 않거나 · 깨진 JSON · 서버 없음 → 같은 화면을 OpenCV (placard_judge 의
        find_placards) 로 판정해 낸다. 로그 칸 src 에 어느 쪽이 냈는지 남긴다.
  GPU: keep_alive 를 짧게 (--keep 30s) — 베이를 고른 뒤에는 모델을 내려 가제보만 GPU 를 쓰게.

  python3 vlm_judge.py --color 초록 --shape 원형 [--model qwen2.5vl:7b] [--size big] [--log /tmp/vlm.csv]
"""
import argparse
import base64
import csv
import json
import math
import os
import sys
import threading
import time
import urllib.request

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from placard_judge import COLORS, SHAPES, find_placards, make_parser  # noqa: E402

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
OLLAMA = 'http://127.0.0.1:11434'
VIEW = '/tp/vlm/view'   # cam_view 가 구독 (보기만)
VIEW_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)   # 늦게 뜬 cam_view 도 마지막 상태를 받게
SIZES = {'big': (1288, 728), 'small': (644, 364)}   # 28 의 배수 (Qwen2.5-VL 이 다시 키우지 않게) — tools/ai/vlm_eval.py 와 같음
PROMPT = ('사진은 무인수상정 전방 카메라다. 도크 뒤쪽 흰 표지판에 그려진 색 도형을 모두 찾아라. '
          '색은 빨강·초록·파랑·노랑·주황 중 하나, 모양은 삼각형·원형·네모 중 하나다. '
          '부표(물 위 공)·벽·하늘은 빼라. 각 도형의 bbox_2d 는 [x1, y1, x2, y2] 픽셀 좌표.')   # vlm_eval.py PL_PROMPT 와 같음
SCHEMA = {'type': 'object', 'properties': {'items': {'type': 'array', 'items': {
    'type': 'object', 'properties': {'color': {'type': 'string'}, 'shape': {'type': 'string'},
                                     'bbox_2d': {'type': 'array', 'items': {'type': 'number'}}},
    'required': ['color', 'shape', 'bbox_2d']}}}, 'required': ['items']}


def norm_color(c):
    c = (c or '').strip().lower()
    for k, ws in {'빨강': ('빨', 'red'), '초록': ('초', '녹', 'green'), '파랑': ('파', 'blue'),
                  '노랑': ('노', 'yellow'), '주황': ('주황', 'orange')}.items():
        if any(x in c for x in ws):
            return k
    return c


def norm_shape(s):
    s = (s or '').strip().lower()
    if any(x in s for x in ('삼각', '세모', 'tri')):
        return '삼각형'
    if any(x in s for x in ('원', '동그라미', 'circ')):
        return '원형'
    if any(x in s for x in ('네모', '사각', 'squ', 'rect')):
        return '네모'
    return s


class VlmJudge(Node):
    def __init__(self, a):
        super().__init__('tp_vlm_judge')
        self.a = a
        self.modes = {int(m) for m in a.modes.split(',')}
        self.br = CvBridge()
        self.img = None
        self.k = None
        self.mode = 0
        self.res = None            # 최근 판정 (확정된 것) — dict(t, bearing, elev, src)
        self.prev = None           # 직전 VLM 관측 방위 (이어 보기)
        self.cnt = 0
        self.done = False          # VLM 이 확정했으면 더 부르지 않고 모델을 내림
        self.pa = make_parser(need_target=False).parse_args([])   # OpenCV 대체 판정 기본값 (placard_judge 와 같음)
        self.pub = self.create_publisher(Point, '/tp/dock/placard', 10)
        self.vpub = self.create_publisher(String, VIEW, VIEW_QOS)   # 카메라 창 (cam_view) 에 VLM 이 하는 일을 보여 줌
        self.n = 0                 # VLM 에 물은 횟수
        self.create_subscription(Image, CAM_IMAGE, lambda m: setattr(self, 'img', m), QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, QOS)
        self.create_subscription(Int32, '/usv/mission/mode', lambda m: setattr(self, 'mode', int(m.data)), 10)
        self.create_subscription(Int32, '/tp/dock/target', self.on_target, 10)
        self.create_timer(1.0 / a.rate, self.tick)
        self.f = open(a.log, 'w', newline='') if a.log else None
        self.w = csv.writer(self.f) if self.f else None
        if self.w:
            self.w.writerow(['t_wall', 'mode', 'src', 'sec', 'n_items', 'target_seen', 'bearing_deg', 'cnt', 'items', 'err'])
        threading.Thread(target=self.loop, daemon=True).start()

    def on_info(self, m):
        self.k = (float(m.k[0]), float(m.k[2]), float(m.k[4]), float(m.k[5]))

    def view(self, state, **kw):
        """cam_view 에 보낼 상태 한 장 (판단에는 안 씀)."""
        d = dict(state=state, model=self.a.model, target=[self.a.color, self.a.shape], n=self.n,
                 confirm=self.a.confirm, t=time.time())
        d.update(kw)
        self.vpub.publish(String(data=json.dumps(d, ensure_ascii=False)))

    def on_target(self, m):
        c, s = divmod(int(m.data), 10)
        if 1 <= c <= len(COLORS) and 1 <= s <= len(SHAPES) and (COLORS[c - 1], SHAPES[s - 1]) != (self.a.color, self.a.shape):
            self.a.color, self.a.shape = COLORS[c - 1], SHAPES[s - 1]
            self.res, self.prev, self.cnt, self.done = None, None, 0, False
            self.get_logger().info(f'도킹 목표 → {self.a.color} {self.a.shape} (Simulink 설정)')
            self.view('ready')

    #  ── 판정 한 번: VLM, 안 되면 OpenCV
    def vlm(self, bgr):
        VW, VH = SIZES[self.a.size]
        ok, png = cv2.imencode('.png', cv2.resize(bgr, (VW, VH), interpolation=cv2.INTER_CUBIC))
        body = json.dumps({'model': self.a.model, 'stream': False, 'format': SCHEMA, 'keep_alive': self.a.keep,
                           'options': {'temperature': 0, 'seed': 0, 'num_predict': 600, 'num_thread': self.a.threads},
                           'messages': [{'role': 'user', 'content': PROMPT,
                                         'images': [base64.b64encode(png.tobytes()).decode()]}]}).encode()
        req = urllib.request.Request(OLLAMA + '/api/chat', data=body, headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, timeout=self.a.timeout) as r:
            raw = json.loads(r.read().decode('utf-8'))['message']['content']
        items = json.loads(raw).get('items', [])
        h, w = bgr.shape[:2]
        out = []
        for it in items:
            bb = it.get('bbox_2d') or []
            if len(bb) == 4 and 0 <= bb[0] <= VW and 0 <= bb[2] <= VW:    # 화면 밖 상자는 버림 (환각)
                out.append(dict(color=norm_color(it.get('color')), shape=norm_shape(it.get('shape')),
                                u=(bb[0] + bb[2]) / 2 * w / VW, v=(bb[1] + bb[3]) / 2 * h / VH,
                                area=abs((bb[2] - bb[0]) * (bb[3] - bb[1])),
                                box=[bb[0] * w / VW, bb[1] * h / VH, bb[2] * w / VW, bb[3] * h / VH]))
        return out

    def opencv(self, bgr):
        return [dict(color=b['색'], shape=b['모양'], u=b['u'], v=b['v'], area=b['면적'],
                     box=[b['x'], b['y'], b['x'] + b['w'], b['y'] + b['h']]) for b in find_placards(bgr, self.pa)]

    def warm(self):
        """모델을 미리 GPU 에 올린다 (첫 요청은 올리는 시간 10 s 넘게 → 제한을 넘기고, 넘긴 요청이 Ollama 안에
        남아 다음 요청까지 줄줄이 늦어짐 — 2026-12-08 가제보에서 겪음). 베이를 고를 때까지 남게 --warm-keep"""
        t0 = time.time()
        self.view('loading')
        try:
            body = json.dumps({'model': self.a.model, 'prompt': 'ok', 'stream': False, 'keep_alive': self.a.warm_keep,
                               'options': {'num_predict': 1}}).encode()
            req = urllib.request.Request(OLLAMA + '/api/generate', data=body, headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(req, timeout=120) as r:
                r.read()
            self.get_logger().info(f'VLM {self.a.model} 올림 ({time.time() - t0:.1f} s)')
            self.view('ready', sec=round(time.time() - t0, 1))
        except Exception as e:
            self.get_logger().warn(f'VLM 을 못 올림 ({e.__class__.__name__}) — 베이 판정은 OpenCV 로')
            self.view('off', err=e.__class__.__name__)

    def unload(self):
        try:
            body = json.dumps({'model': self.a.model, 'prompt': '', 'stream': False, 'keep_alive': 0}).encode()
            req = urllib.request.Request(OLLAMA + '/api/generate', data=body, headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(req, timeout=30) as r:
                r.read()
            self.get_logger().info('VLM 확정 — 모델 내림 (주행 중 GPU · CPU 를 가제보 · Simulink 에 돌려줌)')
        except Exception:
            pass

    def loop(self):
        self.warm()
        while rclpy.ok():
            if self.mode not in self.modes or self.img is None or self.k is None or self.done:
                time.sleep(0.1)
                continue
            fx, cx, fy, cy = self.k
            bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
            t0 = time.time()
            err = ''
            self.n += 1
            self.view('asking', cnt=self.cnt)
            try:
                found, src = self.vlm(bgr), 'vlm'
            except Exception as e:                       # 늦음 · 서버 없음 · 깨진 JSON → OpenCV
                found, src, err = self.opencv(bgr), 'opencv', e.__class__.__name__
            sec = time.time() - t0
            tg = [b for b in found if b['color'] == self.a.color and b['shape'] == self.a.shape]
            bear = None
            if tg:
                p = max(tg, key=lambda b: b['area'])
                bear = math.degrees(math.atan2(p['u'] - cx, fx))
                elev = math.degrees(math.atan2(cy - p['v'], fy))
                if self.prev is not None and abs(bear - self.prev) <= self.a.tol:
                    self.cnt += 1
                else:
                    self.cnt = 1
                self.prev = bear
                if self.cnt >= self.a.confirm or src == 'opencv':     # OpenCV 대체는 placard_judge 처럼 바로
                    self.res = dict(t=time.time(), bearing=bear, elev=elev, src=src)
                    if src == 'vlm':
                        #  VLM 확정 — 더 부르지 않는다 (판정은 결정하는 순간 한 번이면 됨. 계속 부르면 Ollama 가 CPU 를
                        #  써 Windows 쪽 Simulink 가 밀림: 2026-12-08 가제보 벽시계 548 s vs 정상 513 ~ 521 s)
                        self.done = True
            else:
                self.prev, self.cnt = None, 0
            self.view('confirmed' if self.done else ('fallback' if src == 'opencv' else 'seen'),
                      t_img=t0, sec=round(sec, 2), src=src, cnt=self.cnt, err=err,
                      bearing=None if bear is None else round(bear, 1),
                      items=[dict(color=b['color'], shape=b['shape'], box=[round(x, 1) for x in b['box']],
                                  hit=(b['color'], b['shape']) == (self.a.color, self.a.shape)) for b in found])
            if self.done:
                self.unload()
            if self.w:
                its = ' '.join(f"{b['color']}{b['shape']}@{math.degrees(math.atan2(b['u'] - cx, fx)):+.0f}" for b in found)
                self.w.writerow([f'{time.time():.2f}', self.mode, src, f'{sec:.2f}', len(found), int(bool(tg)),
                                 '' if bear is None else f'{bear:.2f}', self.cnt, its, err])
                self.f.flush()

    def tick(self):
        if self.mode not in self.modes:
            return
        m = Point()
        r = self.res
        if r is not None and (self.done or time.time() - r['t'] < self.a.hold):   # VLM 확정 뒤에는 그 판정을 계속 냄
            m.x, m.y, m.z = 1.0, r['bearing'], r['elev']
        self.pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--color', default='초록', choices=COLORS)
    ap.add_argument('--shape', default='원형', choices=SHAPES)
    ap.add_argument('--model', default='qwen2.5vl:7b')
    ap.add_argument('--size', default='big', choices=sorted(SIZES))   # small (644 × 364) 은 표식 4 % 만 찾음 (vlm_eval 2026-12-07)
    ap.add_argument('--modes', default='2,3', help='이 노드가 내는 Stateflow 모드 (placard_judge --quiet-modes 와 같게)')
    ap.add_argument('--confirm', type=int, default=2, help='같은 표식을 이만큼 이어서 보면 냄')
    ap.add_argument('--tol', type=float, default=4.0, help='이어 보기 방위 허용 [deg]')
    ap.add_argument('--hold', type=float, default=4.0, help='마지막 판정을 이만큼 [s] 동안 계속 냄 (5 Hz)')
    ap.add_argument('--timeout', type=float, default=10.0, help='VLM 한 번 기다리는 최대 [s] — 넘으면 OpenCV (가제보와 GPU 를 같이 쓰면 2 ~ 4 s)')
    ap.add_argument('--threads', type=int, default=4, help='Ollama CPU 스레드 (기본 = 물리 코어 8 → 4: MATLAB 몫을 남김)')
    ap.add_argument('--warm-keep', default='6m', help='노드가 뜰 때 미리 올린 모델을 남겨 둘 시간 (출발 ~ 베이 판정까지 약 3 분)')
    ap.add_argument('--keep', default='30s', help='Ollama keep_alive')
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--log', default=None)
    a = ap.parse_args()
    rclpy.init()
    n = VlmJudge(a)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
