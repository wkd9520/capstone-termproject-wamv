#!/usr/bin/env python3
"""vlm_load_test.py — 가산 F2: 가제보와 VLM 을 같은 컴퓨터에서 같이 돌릴 때 무엇이 느려지는지 잰다 (WSL).

  (가제보를 띄운 뒤, Ollama 서버가 떠 있을 때)
  python3 tools/ai/vlm_load_test.py OUT.csv [--model qwen2.5vl:7b] [--n 10]

  단계  A 기준 (VLM 없음) 30 s → B 모델 올리기 → C VLM 판정 N 번 연달아 (지금 카메라 화면) →
        D 모델만 올려 둠 30 s → E 모델 내림 20 s
  2 s 마다 기록: 가제보 RTF (ground truth odom 시각 / 벽시계) · GPS 메시지 수 (WSL 쪽 수신) ·
                 GPU 사용률 · GPU 메모리 (nvidia-smi) · CPU 부하 (/proc/loadavg) · 그 구간 VLM 판정 시간
"""
import argparse
import base64
import csv
import json
import os
import subprocess
import sys
import threading
import time
import urllib.request

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, NavSatFix

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'ros', 'tp_perception'))
from vlm_judge import PROMPT, SCHEMA, SIZES  # noqa: E402

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
OLLAMA = 'http://127.0.0.1:11434'


class Probe(Node):
    def __init__(self):
        super().__init__('tp_vlm_load_test')
        self.br = CvBridge()
        self.img = None
        self.sim = None
        self.gps = 0
        self.create_subscription(Image, '/wamv/sensors/cameras/front_camera_sensor/image_raw',
                                 lambda m: setattr(self, 'img', m), QOS)
        self.create_subscription(Odometry, '/wamv/sensors/position/ground_truth_odometry', self.on_odom, QOS)
        self.create_subscription(NavSatFix, '/wamv/sensors/gps/gps/fix', self.on_gps, QOS)

    def on_odom(self, m):
        self.sim = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_gps(self, m):
        self.gps += 1


def post(path, body, timeout):
    req = urllib.request.Request(OLLAMA + path, data=json.dumps(body).encode(), headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8'))


def gpu():
    try:
        o = subprocess.run(['nvidia-smi', '--query-gpu=utilization.gpu,memory.used', '--format=csv,noheader,nounits'],
                           capture_output=True, text=True, timeout=3).stdout.strip().split(',')
        return float(o[0]), float(o[1])
    except Exception:
        return float('nan'), float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--model', default='qwen2.5vl:7b')
    ap.add_argument('--n', type=int, default=10)
    a = ap.parse_args()
    rclpy.init()
    p = Probe()
    threading.Thread(target=rclpy.spin, args=(p,), daemon=True).start()
    st = {'phase': 'A', 'vlm': []}
    rows = []
    stop = threading.Event()

    def sampler():
        w0, s0, g0 = time.time(), p.sim, p.gps
        while not stop.is_set():
            time.sleep(2.0)
            w1, s1, g1 = time.time(), p.sim, p.gps
            rtf = (s1 - s0) / (w1 - w0) if s0 is not None and s1 is not None else float('nan')
            gu, gm = gpu()
            ld = float(open('/proc/loadavg').read().split()[0])
            v = st['vlm'][:]
            st['vlm'].clear()
            rows.append(dict(t=round(w1, 2), phase=st['phase'], rtf=round(rtf, 3), gps_hz=round((g1 - g0) / (w1 - w0), 1),
                             gpu_util=gu, gpu_mem=gm, load1=ld, vlm_sec=' '.join(f'{x:.2f}' for x in v)))
            print(rows[-1], flush=True)
            w0, s0, g0 = w1, s1, g1

    for _ in range(100):
        if p.img is not None and p.sim is not None:
            break
        time.sleep(0.1)
    threading.Thread(target=sampler, daemon=True).start()
    time.sleep(30)                                          # A 기준
    st['phase'] = 'B'
    t0 = time.time()
    post('/api/generate', {'model': a.model, 'prompt': 'ok', 'stream': False, 'keep_alive': '10m',
                           'options': {'num_predict': 1}}, 180)
    print(f'모델 올림 {time.time() - t0:.1f} s', flush=True)
    st['phase'] = 'C'
    VW, VH = SIZES['big']
    for _ in range(a.n):                                    # C VLM 판정 연달아
        bgr = p.br.imgmsg_to_cv2(p.img, desired_encoding='bgr8')
        ok, png = cv2.imencode('.png', cv2.resize(bgr, (VW, VH), interpolation=cv2.INTER_CUBIC))
        t0 = time.time()
        post('/api/chat', {'model': a.model, 'stream': False, 'format': SCHEMA, 'keep_alive': '10m',
                           'options': {'temperature': 0, 'seed': 0, 'num_predict': 600},
                           'messages': [{'role': 'user', 'content': PROMPT,
                                         'images': [base64.b64encode(png.tobytes()).decode()]}]}, 120)
        st['vlm'].append(time.time() - t0)
    st['phase'] = 'D'
    time.sleep(30)                                          # D 모델만 올려 둠
    post('/api/generate', {'model': a.model, 'prompt': '', 'stream': False, 'keep_alive': 0}, 60)
    st['phase'] = 'E'
    time.sleep(20)                                          # E 내림
    stop.set()
    time.sleep(2.2)
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print('\n단계 | 구간 수 | RTF 평균 (최소) | GPS Hz 평균 (최소) | GPU % 평균 | GPU MB | CPU 부하 | VLM 한 번 [s]')
    for ph in 'ABCDE':
        R = [r for r in rows if r['phase'] == ph]
        if not R:
            continue
        f = lambda k: [r[k] for r in R if r[k] == r[k]]
        vs = [float(x) for r in R for x in r['vlm_sec'].split()]
        print(f"{ph} | {len(R)} | {sum(f('rtf')) / len(f('rtf')):.3f} ({min(f('rtf')):.3f}) | "
              f"{sum(f('gps_hz')) / len(R):.1f} ({min(f('gps_hz')):.1f}) | {sum(f('gpu_util')) / len(R):.0f} | "
              f"{max(f('gpu_mem')):.0f} | {sum(f('load1')) / len(R):.1f} | "
              f"{(sum(vs) / len(vs)) if vs else float('nan'):.2f}")
    p.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
