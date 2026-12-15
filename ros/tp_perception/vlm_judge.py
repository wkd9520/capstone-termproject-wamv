#!/usr/bin/env python3
"""vlm_judge.py — 가산 F2: 도킹 표식을 VLM (Gemini API) 으로 판정해 베이를 고르는 순간에 쓴다.
  (2026-12-15 사용자: 로컬 Ollama qwen2.5vl:7b → Gemini API. 호출은 tools/ai/gemini.py)

placard_judge.py (OpenCV) 와 **같은 토픽 · 같은 꼴**로 낸다 — Simulink (DockSel) 는 바뀌지 않는다.
베이를 고르는 모드 (기본 2 HoldWP1 · 3 ToDock) 에서만 이 노드가 내고, 그동안 placard_judge 는
--quiet-modes 2,3 으로 쉰다. RL 도킹 (4) 의 5 Hz 관측은 OpenCV 그대로 (VLM 은 한 장에 1 ~ 3 s).

  발행  /tp/dock/placard  geometry_msgs/Point   (placard_judge 와 같음)
          x = 0 못 찾음 · 1 색 · 모양 일치 (VLM 이 같은 표식을 --confirm 번 이어서 봤을 때)
          y = 상대방위 [deg] (우현 +) · z = 고각 [deg]
  구독  카메라 · camera_info · /usv/mission/mode (Int32) · /tp/dock/target (Int32, 10·색 + 모양)
  보기  /tp/vlm/view  std_msgs/String (JSON) — 상태 (loading · ready · asking · seen · confirmed · fallback · off) ·
        VLM 이 그린 상자 (원 화면 픽셀) · 걸린 시간. cam_view 가 카메라 창에 VLM 상자로 겹쳐 그린다 (보기만, 2026-12-08)

  안전: VLM 이 --timeout 초 안에 답하지 않거나 · 깨진 JSON · 키 없음 · 인터넷 끊김 · 무료 한도 (429) → 같은 화면을
        OpenCV (placard_judge 의 find_placards) 로 판정해 낸다. 로그 칸 src 에 어느 쪽이 냈는지 남긴다.
  무료 한도: 한 판에 --max-calls 번까지만 묻고 (기본 12) 그 뒤로는 OpenCV. 확정하면 더 묻지 않는다.
  선수 돌림 보정 (2026-12-15): 답은 2 ~ 8 s 전 화면의 방위인데 그동안 배는 WP1 에서 선수를 표식 쪽으로 돌린다
        (wp1_aim). 그대로 내면 DockSel 이 지금 선수 + 옛 방위로 베이를 계산해 어긋난다 (가제보 시험: 8 s 답 동안
        약 13° 돌아 허용 3 m ≈ 7° 를 넘음). → 사진 찍을 때의 IMU 선수각을 같이 들고 있다가
        낼 때 방위 = 사진 방위 + (지금 선수각 − 찍을 때 선수각) 으로 고쳐 낸다. 이어 보기 (--tol) 비교도 같은 식.

  python3 vlm_judge.py --color 초록 --shape 원형 [--model gemini-3.5-flash-lite] [--log /tmp/vlm.csv]
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import Int32, String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'tools', 'ai'))
from placard_judge import COLORS, SHAPES, find_placards, make_parser  # noqa: E402
import gemini  # noqa: E402

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
IMU = '/wamv/sensors/imu/imu/data'
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
VIEW = '/tp/vlm/view'   # cam_view 가 구독 (보기만)
VIEW_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)   # 늦게 뜬 cam_view 도 마지막 상태를 받게
#  Gemini 는 상자를 [ymin, xmin, ymax, xmax] (0 ~ 1000 정규화) 로 내도록 배웠다 — 그 꼴로 묻고 원 화면 픽셀로 바꿈
PROMPT = ('사진은 무인수상정 전방 카메라다. 도크 뒤쪽 흰 표지판에 그려진 색 도형을 모두 찾아라. '
          '색은 빨강·초록·파랑·노랑·주황 중 하나, 모양은 삼각형·원형·네모 중 하나다. '
          '부표(물 위 공)·벽·하늘은 빼라. 각 도형의 box_2d 는 [ymin, xmin, ymax, xmax] 이고 0~1000 으로 정규화한 값.')   # vlm_eval.py PL_PROMPT 와 같음
SCHEMA = {'type': 'OBJECT', 'properties': {'items': {'type': 'ARRAY', 'items': {
    'type': 'OBJECT', 'properties': {'color': {'type': 'STRING'}, 'shape': {'type': 'STRING'},
                                     'box_2d': {'type': 'ARRAY', 'items': {'type': 'NUMBER'}}},
    'required': ['color', 'shape', 'box_2d']}}}, 'required': ['items']}


def quat_yaw(q):
    """ENU 요 [rad] (좌회전 +). 우현 + 방위로는 b_지금 = b_사진 + (요_지금 − 요_사진)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def to_pixels(items, w, h):
    """Gemini 상자 [ymin, xmin, ymax, xmax] (0~1000) → 원 화면 픽셀. 화면 밖 · 꼴이 틀린 상자는 버림 (환각)"""
    out = []
    for it in items:
        bb = it.get('box_2d') or []
        if len(bb) != 4 or not all(0 <= v <= 1000 for v in bb) or bb[2] <= bb[0] or bb[3] <= bb[1]:
            continue
        y1, x1, y2, x2 = bb[0] * h / 1000, bb[1] * w / 1000, bb[2] * h / 1000, bb[3] * w / 1000
        out.append(dict(color=norm_color(it.get('color')), shape=norm_shape(it.get('shape')),
                        u=(x1 + x2) / 2, v=(y1 + y2) / 2, area=(x2 - x1) * (y2 - y1), box=[x1, y1, x2, y2]))
    return out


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
        self.done = False          # VLM 이 확정했으면 더 부르지 않음 (무료 한도 아낌)
        self.pa = make_parser(need_target=False).parse_args([])   # OpenCV 대체 판정 기본값 (placard_judge 와 같음)
        self.pub = self.create_publisher(Point, '/tp/dock/placard', 10)
        self.vpub = self.create_publisher(String, VIEW, VIEW_QOS)   # 카메라 창 (cam_view) 에 VLM 이 하는 일을 보여 줌
        self.n = 0                 # VLM 에 물은 횟수
        self.create_subscription(Image, CAM_IMAGE, lambda m: setattr(self, 'img', m), QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, QOS)
        self.yaw = None            # 지금 선수각 (ENU 요, rad) — 옛 화면 방위를 지금 선수로 고칠 때
        self.create_subscription(Imu, IMU, lambda m: setattr(self, 'yaw', quat_yaw(m.orientation)), QOS)
        self.create_subscription(Int32, '/usv/mission/mode', lambda m: setattr(self, 'mode', int(m.data)), 10)
        self.create_subscription(Int32, '/tp/dock/target', self.on_target, 10)
        self.create_timer(1.0 / a.rate, self.tick)
        self.f = open(a.log, 'w', newline='') if a.log else None
        self.w = csv.writer(self.f) if self.f else None
        if self.w:
            self.w.writerow(['t_wall', 'mode', 'src', 'sec', 'n_items', 'target_seen', 'bearing_deg', 'cnt', 'items', 'err',
                             'turn_deg'])   # turn_deg = 답을 기다리는 동안 배가 돈 각 (좌 +)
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
        if self.n > self.a.max_calls:
            raise gemini.GeminiError(f'한 판 {self.a.max_calls} 번 다 씀')
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        o, raw, meta = gemini.generate_json(self.a.model, [gemini.image_part(jpg.tobytes()), gemini.text_part(PROMPT)],
                                            schema=SCHEMA, timeout=self.a.timeout, retries=0)   # 주행 중 — 안 되면 이 장면은 OpenCV
        h, w = bgr.shape[:2]
        return to_pixels(o.get('items', []), w, h)

    def opencv(self, bgr):
        return [dict(color=b['색'], shape=b['모양'], u=b['u'], v=b['v'], area=b['면적'],
                     box=[b['x'], b['y'], b['x'] + b['w'], b['y'] + b['h']]) for b in find_placards(bgr, self.pa)]

    def warm(self):
        """키가 있는지만 본다 (요청은 안 보냄 — 무료 한도 아낌). 없으면 베이 판정은 처음부터 OpenCV"""
        try:
            gemini.api_key()
            self.get_logger().info(f'VLM {self.a.model} (Gemini API) — 베이를 고르는 모드에서 물음')
            self.view('ready')
        except gemini.GeminiError as e:
            self.get_logger().warn(f'VLM 못 씀 ({e}) — 베이 판정은 OpenCV 로')
            self.view('off', err='GeminiError')

    def loop(self):
        self.warm()
        while rclpy.ok():
            if self.mode not in self.modes or self.img is None or self.k is None or self.done:
                time.sleep(0.1)
                continue
            fx, cx, fy, cy = self.k
            bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
            yaw0 = self.yaw            # 이 화면을 찍을 때 선수각
            t0 = time.time()
            err = ''
            self.n += 1
            self.view('asking', cnt=self.cnt)
            try:
                found, src = self.vlm(bgr), 'vlm'
            except Exception as e:                       # 늦음 · 키 없음 · 한도 · 깨진 JSON → OpenCV
                found, src, err = self.opencv(bgr), 'opencv', (str(e)[:40] if isinstance(e, gemini.GeminiError) else e.__class__.__name__)
            sec = time.time() - t0
            tg = [b for b in found if b['color'] == self.a.color and b['shape'] == self.a.shape]
            bear = None
            if tg:
                p = max(tg, key=lambda b: b['area'])
                bear = math.degrees(math.atan2(p['u'] - cx, fx))
                elev = math.degrees(math.atan2(cy - p['v'], fy))
                #  선수와 상관없는 방위 (사진 방위 − 찍을 때 요) — 다른 선수에서 찍은 두 답도 견줄 수 있게
                wb = bear - math.degrees(yaw0) if yaw0 is not None else None
                key = wb if wb is not None else bear      # IMU 가 없으면 예전처럼 사진 방위끼리
                if self.prev is not None and abs(wrap_deg(key - self.prev)) <= self.a.tol:
                    self.cnt += 1
                else:
                    self.cnt = 1
                self.prev = key
                if self.cnt >= self.a.confirm or src == 'opencv':     # OpenCV 대체는 placard_judge 처럼 바로
                    self.res = dict(t=time.time(), bearing=bear, wb=wb, elev=elev, src=src)
                    if src == 'vlm':
                        #  VLM 확정 — 더 부르지 않는다 (판정은 결정하는 순간 한 번이면 됨 · 무료 한도 아낌)
                        self.done = True
            else:
                self.prev, self.cnt = None, 0
            self.view('confirmed' if self.done else ('fallback' if src == 'opencv' else 'seen'),
                      t_img=t0, yaw_img=yaw0, sec=round(sec, 2), src=src, cnt=self.cnt, err=err,
                      bearing=None if bear is None else round(bear, 1),
                      items=[dict(color=b['color'], shape=b['shape'], box=[round(x, 1) for x in b['box']],
                                  hit=(b['color'], b['shape']) == (self.a.color, self.a.shape)) for b in found])
            if self.w:
                its = ' '.join(f"{b['color']}{b['shape']}@{math.degrees(math.atan2(b['u'] - cx, fx)):+.0f}" for b in found)
                turn = '' if yaw0 is None or self.yaw is None else f'{wrap_deg(math.degrees(self.yaw - yaw0)):.2f}'
                self.w.writerow([f'{time.time():.2f}', self.mode, src, f'{sec:.2f}', len(found), int(bool(tg)),
                                 '' if bear is None else f'{bear:.2f}', self.cnt, its, err, turn])
                self.f.flush()

    def tick(self):
        if self.mode not in self.modes:
            return
        m = Point()
        r = self.res
        if r is not None and (self.done or time.time() - r['t'] < self.a.hold):   # VLM 확정 뒤에는 그 판정을 계속 냄
            b = r['bearing']
            if r.get('wb') is not None and self.yaw is not None:    # 지금 선수로 고친 방위
                b = wrap_deg(r['wb'] + math.degrees(self.yaw))
            m.x, m.y, m.z = 1.0, b, r['elev']
        self.pub.publish(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--color', default='초록', choices=COLORS)
    ap.add_argument('--shape', default='원형', choices=SHAPES)
    ap.add_argument('--model', default=gemini.vlm_model())
    ap.add_argument('--modes', default='2,3', help='이 노드가 내는 Stateflow 모드 (placard_judge --quiet-modes 와 같게)')
    ap.add_argument('--confirm', type=int, default=2, help='같은 표식을 이만큼 이어서 보면 냄')
    ap.add_argument('--tol', type=float, default=4.0, help='이어 보기 방위 허용 [deg]')
    ap.add_argument('--hold', type=float, default=4.0, help='마지막 판정을 이만큼 [s] 동안 계속 냄 (5 Hz)')
    ap.add_argument('--timeout', type=float, default=10.0, help='VLM 한 번 기다리는 최대 [s] — 넘으면 OpenCV')
    ap.add_argument('--max-calls', type=int, default=12, help='한 판에 Gemini 에 묻는 최대 횟수 (무료 한도) — 넘으면 OpenCV')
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
