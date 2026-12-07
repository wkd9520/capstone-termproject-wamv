#!/usr/bin/env python3
"""rl_pilot.py — Unity 게이트 정책(GateNavigation.onnx)을 WAM-V 에 이식하는 지령 노드 (P3).

정책은 지령(속도 · 선회율)만 낸다. PID · 추력 배분은 Simulink 안에 있다 (요구조건 C2).
Simulink RlSeam 이 받아 쓸지 말지를 정한다 (rl_mode 0 끔 · 1 개루프 기록 · 2 폐루프).

  구독  /usv/mission/mode  Int32      Simulink Stateflow 모드 (1 = Gate 일 때만 동작)
        /tp/band_scan      LaserScan  cloud_band_scan.py 의 높이 띠 가상 스캔
        카메라 image_raw · camera_info
        /rl/recover        Int32      빨강 잃으면 제자리 선회 1 켬 · 0 끔 (Simulink 설정 블록 — 받으면 --recover 를 덮음)
        /wamv/sensors/position/ground_truth_odometry   전진 속도 u · 선회율 r (강의 Navigation 과 같은 출처)
  발행  /rl/command  geometry_msgs/Twist   linear.x = 속도 지령 u [m/s], angular.z = 선회율 지령 [rad/s, NED, 우현 +]
        /rl/active   std_msgs/Bool         정책이 지령을 내는 중

축척 — 길이 k (TP m = k × Unity m), 속도 u_max (TP) ↔ 0.5 m/s (Unity) 로 두면
        시간 τ = k · 0.5 / u_max  (TP s = τ × Unity s), 각속도 TP = Unity / τ, 결정 주기 0.1 τ s
관측 — 학습 코드 GateNavigationAgent.cs CollectObservations · ML-Agents RayPerceptionSensor 규약
  obs_0 [202] = 101 레이 × [안 맞음 1/0, 거리/12] — 순서 0°, 우 Δ, 좌 Δ, 우 2Δ, 좌 2Δ … (Δ = 88.5/50°)
  obs_1 [10]  = u · r · 이전 조향 · 이전 스로틀 · 초록 [검출, 화면X, 거리/12] · 빨강 [검출, 화면X, 거리/12]
                화면X = tan β / tan 36.5° (학습 카메라 수직 58° · 4:3 의 수평 반화각)
행동 — [0] 스로틀 · [1] 조향 (-1 ~ 1, 조향 + = 우현). 학습 차량처럼 결정마다 0.8^5 만큼 이전 값이 남는다
        ω_U = v_U · tan(45° · s) / 0.35,  ω_TP = ω_U / τ,  u_TP = max(throttle, 0) · u_max

도킹 (P4) — mode 4 에서 UGVDocking 정책. obs_1 = u · r · 이전 조향 · 이전 스로틀 · 목표 모양 one-hot(0 원 · 1 삼각형 · 2 네모)
        · 표식 보임 · 화면X · 화면Y (UGVDockingAgent.cs CollectObservations). 표식은 placard_judge.py 가 /tp/dock/placard 로 줌
        화면Y = tan(고각) / tan 29° (학습 카메라 수직 58°). 축척 · 속도는 정책마다 따로 (--k-dock · --umax-dock)

  python3 rl_pilot.py [--k 11] [--umax 1.2] [--k-dock 17] [--umax-dock 0.8] [--dock-shape 원형]
                      [--force-mode 1|4] [--log /tmp/rl/run]
"""
import argparse
import csv
import math
import os
import signal
import time

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool, Int32

#  정책 — Unity ML-Agents 로 학습한 원본 (Gate_v1 · Docking_tol003) 의 사본을 저장소 rl/models 에 둔다
MODELS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'models')
MODEL = os.path.join(MODELS, 'GateNavigation.onnx')
DOCK_MODEL = os.path.join(MODELS, 'UGVDocking-499959.onnx')
CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
ODOM = '/wamv/sensors/position/ground_truth_odometry'
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

# 학습 쪽 상수 (GateCourseBuilder.cs · GateNavigationAgent.cs)
U_RAYS_PER_DIR = 50
U_MAX_RAY_DEG = 88.5
U_RANGE = 12.0          # 라이다 · 부표 거리 정규화 [m]
U_VMAX = 0.5            # maxPhysicalSpeed [m/s]
U_WHEELBASE = 0.35
U_STEER_MAX = math.radians(45.0)
U_CAM_HALF = math.radians(36.5)
U_CAM_VHALF = math.radians(29.0)
U_LERP_KEEP = 0.8 ** 5  # Lerp(…, 0.02·10) 을 결정 주기 5 스텝 동안
GATE_MODE = 1
DOCK_MODE = 4
SHAPE_IDX = {'원형': 0, '삼각형': 1, '네모': 2}   # UGVDocking 마커 0 원 · 1 삼각형 · 2 사각형

# OpenCV HSV — tp_percep.py 와 같은 값 (search_color.py 와 공유)
COLORS = {
    'green': [((40, 60, 40), (85, 255, 255))],
    'red': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
}
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def ray_angles_starboard():
    """ML-Agents GetRayAngles 순서를 '우현 + 상대방위 [rad]' 로."""
    d = U_MAX_RAY_DEG / U_RAYS_PER_DIR
    a = [0.0]
    for i in range(1, U_RAYS_PER_DIR + 1):
        a += [+i * d, -i * d]       # 90-iΔ (센서 +X = 차량 우현) 먼저, 그다음 90+iΔ
    return np.radians(np.array(a, np.float32))


def blobs(hsv, ranges, min_area):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    W = hsv.shape[1]
    for c in cnts:
        ar = cv2.contourArea(c)
        if ar >= min_area:
            x, _, w, _ = cv2.boundingRect(c)
            out.append((ar, x + w / 2.0, w, x <= 1 or x + w >= W - 1))   # 면적, 중심 u, 폭, 화면 가장자리에 걸림
    return out


class RlPilot(Node):
    def __init__(self, a):
        super().__init__('tp_rl_pilot')
        self.a = a
        so = ort.SessionOptions()
        so.log_severity_level = 3
        self.pols = {}
        for mode, path, k, umax in ((GATE_MODE, a.model, a.k, a.umax),
                                    (DOCK_MODE, a.dock_model, a.k_dock, a.umax_dock)):
            sess = ort.InferenceSession(path, sess_options=so, providers=['CPUExecutionProvider'])
            tau = k * U_VMAX / umax
            self.pols[mode] = dict(sess=sess, outs=[o.name for o in sess.get_outputs()],
                                   ins=[i.name for i in sess.get_inputs()], k=k, umax=umax, tau=tau,
                                   dt=0.1 * tau if a.dt <= 0 else a.dt)
        self.placard = None
        self.t_placard = 0.0
        self.t_last = 0.0
        self.rays = ray_angles_starboard()
        self.br = CvBridge()
        self.mode = a.force_mode
        self.t_mode = 0.0
        self.cur = 0
        self.scan = self.img = self.fx = self.cx = None
        self.u = self.r = 0.0
        self.pose = None                   # (동 x, 북 y, ENU 선수각) — 부표 기억용
        self.reset()
        self.pub_cmd = self.create_publisher(Twist, '/rl/command', 10)
        self.pub_act = self.create_publisher(Bool, '/rl/active', 10)
        self.create_subscription(Int32, '/usv/mission/mode', self.on_mode, 10)
        self.create_subscription(LaserScan, '/tp/band_scan', lambda m: setattr(self, 'scan', m), 10)
        self.create_subscription(Image, CAM_IMAGE, lambda m: setattr(self, 'img', m), SENSOR_QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Odometry, ODOM, self.on_odom, SENSOR_QOS)
        self.create_subscription(Point, '/tp/dock/placard', self.on_placard, 10)
        self.create_subscription(Int32, '/tp/dock/target', self.on_target, 10)
        self.create_subscription(Int32, '/rl/recover', self.on_recover, 10)
        self.create_timer(0.05, self.tick)
        self.log = None
        self.obs0 = []
        if a.log:
            self.f = open(a.log + '.csv', 'w', newline='')
            self.log = csv.writer(self.f)
            self.log.writerow(['t_wall', 'mode', 'u', 'r'] + [f'o1_{i}' for i in range(10)] +
                              ['hits', 'min_frac', 'thr_raw', 'str_raw', 'thr', 'str', 'u_cmd', 'w_cmd', 'mem_red', 'mem_green', 'recover'])
        for m, q in self.pols.items():
            self.get_logger().info(f'mode {m}: k={q["k"]} umax={q["umax"]} tau={q["tau"]:.2f} dt={q["dt"]:.3f}s')

    def reset(self):
        self.mem = np.zeros((1, 1, 128), np.float32)
        self.thr = self.str = 0.0
        self.active = False
        self.bmem = {c: None for c in COLORS}   # 부표 기억 (월드 x, y, 마지막으로 본 시각)
        self.mem_used = {c: 0 for c in COLORS}
        self.seen = {c: False for c in COLORS}  # 이번 결정에서 카메라로 실제 본 색
        self.rec = None                         # 빨강 잃음 → 제자리 선회 중이면 (시작 시각, 월드 x, y)
        self.n_rec = 0

    def on_mode(self, m):
        if not self.a.force_mode:
            self.mode = int(m.data)
            self.t_mode = time.time()

    def on_target(self, m):
        """Simulink 설정 블록의 도킹 목표 (10·색 + 모양). 모양 1 삼각형 · 2 원형 · 3 네모 (placard_judge SHAPES 순서)."""
        s = int(m.data) % 10
        names = ['삼각형', '원형', '네모']
        if 1 <= s <= 3 and names[s - 1] != self.a.dock_shape:
            self.a.dock_shape = names[s - 1]
            self.get_logger().info(f'도킹 표식 모양 → {self.a.dock_shape} (Simulink 설정)')

    def on_recover(self, m):
        """Simulink 설정 블록의 '빨강 잃으면 제자리 선회' (1 켬 · 0 끔). 받으면 --recover 를 덮는다."""
        v = int(m.data != 0)
        if v != self.a.recover:
            self.a.recover = v
            if not v:
                self.rec = None
            self.get_logger().info(f'빨강 잃으면 제자리 선회 → {"켬" if v else "끔"} (Simulink 설정)')

    def on_placard(self, m):
        self.placard = m
        self.t_placard = time.time()

    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def on_odom(self, m):
        self.u = float(m.twist.twist.linear.x)       # 선체 좌표 전진
        self.r = -float(m.twist.twist.angular.z)     # ENU(좌 +) → NED(우 +)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.pose = (float(p.x), float(p.y),
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    # ---- 부표 기억 (2026-12-01, 사용자 "빨강 기억을 해보자") ---------------------
    #  G5 에서 왼쪽으로 크게 틀면 G5 빨강이 화각 밖으로 나가고, 정책은 빨강 없이 초록만 보여 바로잡지 못했다.
    #  본 부표의 월드 위치를 적어 두고, 안 보이게 된 뒤 mem_sec 동안은 지금 자세에서 다시 계산한 방위 · 거리를
    #  관측으로 넣는다 (화각 밖이면 화면X 는 ±1 가장자리). 부표가 옆 (|방위| ≥ 90°) 으로 지나가면 버린다
    def mem_store(self, c, b, d):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        f, l = d * math.cos(b), -d * math.sin(b)          # 선체 좌표 (전진, 좌현) — b 는 우현 +
        self.bmem[c] = (x + f * math.cos(yaw) - l * math.sin(yaw),
                        y + f * math.sin(yaw) + l * math.cos(yaw), time.time())

    def rel(self, wx, wy):
        """월드 점의 (우현 + 방위, 거리, 선체 전진 성분)."""
        x, y, yaw = self.pose
        dx, dy = wx - x, wy - y
        f = dx * math.cos(yaw) + dy * math.sin(yaw)
        l = -dx * math.sin(yaw) + dy * math.cos(yaw)
        return math.atan2(-l, f), math.hypot(f, l), f

    # ---- 빨강 잃으면 제자리 선회 (2026-12-01, 사용자) -------------------------------
    #  "빨강이 사라지면 기억해 둔 방향으로 제자리에서 헤딩만 돌리고, 화각에 빨강 · 초록이 모두 들어오면 다시 RL"
    #  시작: 게이트에서 빨강이 안 보이고 초록은 보임 · 기억한 빨강이 rec_age 초 안에 본 것 · 아직 앞 (전진 성분 > 0)
    #        · rec_min_dist 보다 멂 · 화각 밖 → 속력 0, 기억한 빨강이 화면 rec_aim_deg 에 오도록 선회율 지령
    #  끝: 빨강 · 초록을 둘 다 실제로 봄 (→ RL, 조향 기억 0) · rec_tmax 초 · 기억한 빨강이 옆을 지남
    #  (게이트를 제대로 지날 때는 다음 게이트 빨강이 보이거나 초록도 함께 화각을 벗어나므로 걸리지 않는다)
    def recover(self, now):
        a = self.a
        if not a.recover or self.pose is None:
            return None
        if self.rec is None:
            e = self.bmem['red']
            if self.seen['red'] or not self.seen['green'] or e is None or now - e[2] > a.rec_age:
                return None
            b, d, f = self.rel(e[0], e[1])
            if f <= 0 or d < a.rec_min_dist or abs(b) <= U_CAM_HALF:
                return None
            self.rec = (now, e[0], e[1])
            self.n_rec += 1
            self.get_logger().info(f'빨강 잃음 → 제자리 선회 #{self.n_rec} (방위 {math.degrees(b):+.0f}°, {d:.1f} m)')
        t0, wx, wy = self.rec
        b, d, f = self.rel(wx, wy)
        why = ''
        if self.seen['red'] and self.seen['green']:
            why = '빨강 · 초록 보임'
        elif now - t0 > a.rec_tmax:
            why = '시간 한계'
        elif f <= 0:
            why = '빨강이 옆을 지남'
        if why:
            self.get_logger().info(f'제자리 선회 끝 ({why}, {now - t0:.1f} s) → RL')
            self.rec = None
            self.str = 0.0
            return None
        return float(np.clip(a.rec_gain * (b - math.radians(a.rec_aim_deg)), -a.wmax, a.wmax))

    def mem_recall(self, c, full):
        e = self.bmem[c]
        if e is None or self.pose is None or time.time() - e[2] > self.a.mem_sec:
            return None
        x, y, yaw = self.pose
        dx, dy = e[0] - x, e[1] - y
        f = dx * math.cos(yaw) + dy * math.sin(yaw)
        l = -dx * math.sin(yaw) + dy * math.cos(yaw)
        if f <= 0.0:
            self.bmem[c] = None
            return None
        b, d = math.atan2(-l, f), math.hypot(f, l)
        if d > full:
            return None
        return b, d

    # ---- 관측 -------------------------------------------------------------
    def scan_range(self, bearing, half):
        """우현 + 방위 bearing [rad] ± half 안의 최소 거리 (없으면 inf)."""
        s = self.scan
        rg = np.asarray(s.ranges, np.float32)
        ang = -bearing                                 # LaserScan 은 좌현 +
        i0 = int(math.floor((ang - half - s.angle_min) / s.angle_increment))
        i1 = int(math.floor((ang + half - s.angle_min) / s.angle_increment))
        idx = np.arange(i0, i1 + 1) % rg.size
        return float(np.min(rg[idx]))

    def obs_lidar(self):
        full = self.pols[self.cur]['k'] * U_RANGE
        lim = min(full, self.scan.range_max)
        half = math.radians(U_MAX_RAY_DEG / U_RAYS_PER_DIR) / 2
        o = np.zeros(202, np.float32)
        for i, b in enumerate(self.rays):
            d = self.scan_range(float(b), half)
            if d <= lim:
                o[2 * i] = 0.0
                o[2 * i + 1] = d / full
            else:
                o[2 * i] = 1.0
                o[2 * i + 1] = 1.0
        return o

    def obs_buoys(self):
        """초록 · 빨강 각각 '보이는 가장 가까운' 부표 [검출, 화면X, 거리/12k]."""
        res = {c: (0.0, 0.0, 0.0) for c in COLORS}
        self.seen = {c: False for c in COLORS}
        if self.img is None or self.fx is None:
            return res
        hsv = cv2.cvtColor(self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8'), cv2.COLOR_BGR2HSV)
        full = self.pols[GATE_MODE]['k'] * U_RANGE
        for c, rngs in COLORS.items():
            cand = []
            for _, u, w, edge in blobs(hsv, rngs, self.a.min_area):
                b = math.atan2(u - self.cx, self.fx)
                if abs(b) > U_CAM_HALF:
                    continue
                d = self.scan_range(b, math.radians(self.a.fuse_deg))
                if not math.isfinite(d) or d > full:
                    continue
                #  크기 검사 (2026-11-30): 거리 d 의 게이트 부표 (반지름 buoy_r) 라면 화면 폭 ≈ fx·2r/d.
                #  그보다 훨씬 작으면 라이다가 잡은 가까운 물체 뒤의 **먼** 같은 색 물체다
                #  (G5 지날 때 43 m 밖 탐색 빨강이 9.7 m 앞 G6 초록의 라이다 거리를 얻어 '왼쪽 빨강' 으로 보였고,
                #   정책이 왼쪽으로 틀어 진짜 G6 빨강을 화각에서 놓쳤다). 가장자리에 걸려 잘린 덩어리는 검사하지 않는다
                if self.a.size_ratio > 0 and not edge and w < self.a.size_ratio * self.fx * 2 * self.a.buoy_r / max(d, 0.5):
                    continue
                cand.append((b, d))
            #  지나가는 부표 대신 다음 부표 (2026-11-30): 옆으로 pass_deg 넘게 벗어나 pass_dist 안에 있는 부표는
            #  '지금 지나가는 것' — 같은 색이 그보다 앞쪽에 또 보이면 앞쪽 것 중 가장 가까운 것을 넘긴다.
            #  (G4 빨강이 오른쪽 옆 4 m 에 붙어 G5 빨강을 가려, 정책이 왼쪽으로 −42° 까지 틀었다)
            passing = lambda bd: abs(bd[0]) > math.radians(self.a.pass_deg) and bd[1] < self.a.pass_dist  # noqa: E731
            ahead = [bd for bd in cand if not passing(bd)]
            pool = ahead if (self.a.pass_deg > 0 and ahead) else cand
            best = min(pool, key=lambda bd: bd[1]) if pool else None
            self.mem_used[c] = 0
            self.seen[c] = best is not None
            if best:
                if c in self.a.mem_colors or (self.a.recover and c == 'red'):
                    self.mem_store(c, *best)
            elif self.a.mem_sec > 0 and c in self.a.mem_colors:
                best = self.mem_recall(c, full)
                self.mem_used[c] = int(best is not None)
            if best:
                res[c] = (1.0, float(np.clip(math.tan(best[0]) / math.tan(U_CAM_HALF), -1, 1)),
                          float(np.clip(best[1] / full, 0, 1)))
        return res

    # ---- 결정 -------------------------------------------------------------
    def obs_placard(self):
        """도킹: 지정 표식 [보임, 화면X, 화면Y] — 학습 카메라 화각 밖이면 안 보임."""
        m = self.placard
        if m is None or time.time() - self.t_placard > 1.0 or m.x < 0.5:
            return [0.0, 0.0, 0.0]
        nx = math.tan(math.radians(m.y)) / math.tan(U_CAM_HALF)
        ny = math.tan(math.radians(m.z)) / math.tan(U_CAM_VHALF)
        if abs(nx) > 1 or abs(ny) > 1:
            return [0.0, 0.0, 0.0]
        return [1.0, nx, ny]

    def tick(self):
        if not self.a.force_mode and time.time() - self.t_mode > 2.0:
            self.mode = 0                  # Simulink 이 멈춤 (판 사이) → 다음 판에서 기억을 0 부터
        if self.mode not in self.pols or self.scan is None:
            if self.active:
                self.reset()
                self.pub_act.publish(Bool(data=False))
            self.cur = 0
            return
        if self.cur != self.mode:          # 정책이 바뀌면 LSTM · 행동 기억을 0 으로
            self.reset()
            self.cur = self.mode
            self.t_last = 0.0
        q = self.pols[self.cur]
        now = time.time()
        if now - self.t_last < q['dt']:
            return
        self.t_last = now
        self.active = True
        o0 = self.obs_lidar()
        head = [self.u * U_VMAX / q['umax'], self.r * q['tau'], self.str, self.thr]
        if self.cur == GATE_MODE:
            bu = self.obs_buoys()
            o1 = np.array(head + [*bu['green'], *bu['red']], np.float32)
        else:
            oh = [0.0, 0.0, 0.0]
            oh[SHAPE_IDX[self.a.dock_shape]] = 1.0
            o1 = np.array(head + oh + self.obs_placard(), np.float32)
        feeds = {'obs_0': o0[None, :], 'obs_1': o1[None, :], 'recurrent_in': self.mem}
        if 'action_masks' in q['ins']:
            feeds['action_masks'] = np.ones((1, 1), np.float32)
        res = dict(zip(q['outs'], q['sess'].run(q['outs'], feeds)))
        self.mem = res['recurrent_out'].reshape(1, 1, 128).astype(np.float32)
        t_raw, s_raw = [float(v) for v in res['deterministic_continuous_actions'].ravel()[:2]]
        t_raw, s_raw = float(np.clip(t_raw, -1, 1)), float(np.clip(s_raw, -1, 1))
        self.thr = t_raw + (self.thr - t_raw) * U_LERP_KEEP
        self.str = s_raw + (self.str - s_raw) * U_LERP_KEEP
        v_u = self.u * U_VMAX / q['umax']
        w_u = v_u * math.tan(self.str * U_STEER_MAX) / U_WHEELBASE if abs(v_u) > 0.1 else 0.0   # 학습 차량: |v| > 0.1 일 때만 조향
        w_cmd = float(np.clip(w_u / q['tau'], -self.a.wmax, self.a.wmax))
        u_cmd = max(self.thr, 0.0) * q['umax']
        w_rec = self.recover(now) if self.cur == GATE_MODE else None
        if w_rec is not None:              # 제자리 선회 — 정책은 계속 돌려 LSTM 을 이어 가되 지령은 덮어씀
            u_cmd, w_cmd = 0.0, w_rec
        cmd = Twist()
        cmd.linear.x = u_cmd
        cmd.angular.z = w_cmd
        self.pub_cmd.publish(cmd)
        self.pub_act.publish(Bool(data=True))
        if self.log:
            hits = int(np.sum(o0[0::2] < 0.5))
            mf = float(np.min(o0[1::2]))
            self.log.writerow([f'{time.time():.3f}', self.mode, f'{self.u:.3f}', f'{self.r:.4f}'] +
                              [f'{v:.4f}' for v in o1] +
                              [hits, f'{mf:.4f}', f'{t_raw:.4f}', f'{s_raw:.4f}', f'{self.thr:.4f}',
                               f'{self.str:.4f}', f'{u_cmd:.3f}', f'{w_cmd:.4f}',
                               self.mem_used['red'], self.mem_used['green'], int(self.rec is not None)])
            self.obs0.append(o0)
            if len(self.obs0) % 20 == 0:
                self.f.flush()

    def close(self):
        if self.log:
            self.f.close()
            if self.obs0:
                np.save(self.a.log + '_obs0.npy', np.array(self.obs0, np.float32))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default=MODEL)
    ap.add_argument('--dock-model', default=DOCK_MODEL)
    ap.add_argument('--k', type=float, default=11.0, help='길이 축척 TP/Unity (P3 폐루프 비교: 11 이 6/6 · 접촉 0 · 여유 최대)')
    ap.add_argument('--umax', type=float, default=1.2, help='Unity 0.5 m/s 에 대응하는 TP 속도 [m/s]')
    ap.add_argument('--k-dock', type=float, default=17.0, help='도킹 길이 축척 (베이 폭 8 m / 학습 0.467 m)')
    ap.add_argument('--umax-dock', type=float, default=0.8, help='도킹: Unity 0.5 m/s 에 대응하는 TP 속도 [m/s]')
    ap.add_argument('--dock-shape', default='원형', choices=list(SHAPE_IDX), help='지정 표식 모양 (one-hot)')
    ap.add_argument('--wmax', type=float, default=0.35, help='선회율 지령 한계 [rad/s]')
    ap.add_argument('--dt', type=float, default=0.0, help='결정 주기 [s] (0 이면 0.1 τ)')
    ap.add_argument('--min-area', type=float, default=60.0)
    ap.add_argument('--fuse-deg', type=float, default=3.0, help='색 방위 ± 이 각 안의 라이다 최소 거리를 부표 거리로')
    ap.add_argument('--buoy-r', type=float, default=0.75, help='게이트 부표 반지름 [m] (haeyangnuri sphere_buoy)')
    ap.add_argument('--size-ratio', type=float, default=0.5,
                    help='덩어리 폭이 거리로 기대한 폭의 이 배보다 작으면 먼 물체로 보고 버림 (0 = 검사 안 함)')
    ap.add_argument('--pass-deg', type=float, default=0.0,
                    help='옆으로 이 각 넘게 벗어나고 pass-dist 안이면 지나가는 부표 — 앞쪽 같은 색이 있으면 그것을 넘김 (0 = 늘 가장 가까운 것)')
    ap.add_argument('--pass-dist', type=float, default=6.0)
    ap.add_argument('--mem-sec', type=float, default=0.0,
                    help='부표 기억 [s] — 화각에서 사라진 부표를 이 시간 동안 자세로 다시 계산해 넣음 (0 끔)')
    ap.add_argument('--mem-colors', default='red', help='기억할 색 (쉼표, 예: red 또는 red,green)')
    ap.add_argument('--recover', type=int, default=0, help='빨강 잃으면 제자리 선회 → 빨강 · 초록 보이면 RL (1 켬) — Simulink 가 /rl/recover 를 보내면 그 값을 따름 (설정 블록 기본 켬)')
    ap.add_argument('--rec-aim-deg', type=float, default=25.0, help='제자리 선회: 기억한 빨강을 화면 이 방위 (우현 +) 에 오게')
    ap.add_argument('--rec-gain', type=float, default=1.0, help='제자리 선회: 선회율 = 이 값 × 방위 오차 [1/s]')
    ap.add_argument('--rec-tmax', type=float, default=8.0, help='제자리 선회 최대 시간 [s]')
    ap.add_argument('--rec-age', type=float, default=3.0, help='이 초 안에 본 빨강만 기억으로 씀')
    ap.add_argument('--rec-min-dist', type=float, default=3.0, help='기억한 빨강이 이보다 가까우면 (지나가는 중) 안 함 [m]')
    ap.add_argument('--force-mode', type=int, default=0, help='Simulink 없이 이 모드로 (정지 시험: 1 게이트 · 4 도킹)')
    ap.add_argument('--log', default='')
    a = ap.parse_args()
    a.mem_colors = [c.strip() for c in a.mem_colors.split(',') if c.strip()]
    rclpy.init()
    n = RlPilot(a)

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.close()
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
