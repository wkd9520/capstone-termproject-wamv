#!/usr/bin/env python3
"""vlm_capture.py — 가산 F2 데이터셋: 가제보 정지 자세마다 원본 카메라 화면 + 정답(기하) 저장 (WSL).

  (가제보를 띄운 뒤)  python3 tools/ai/vlm_capture.py OUT [--sets 0,1,2,3] [--only dock|search|neg]
  - 배를 강의 goto.sh 로 순간이동 → 2.5 s 뒤 화면 1 장 + ground truth odom
  - 정답은 손 라벨이 아니라 월드 좌표 (haeyangnuri.sdf) 와 배 자세로 계산: 화각(±40°) 안 · 60 m 안 물체의 색 · 모양 · 방위
  - 표식 조합 바꾸기 (--sets): 0 = 월드 그대로 (파랑 네모 · 초록 원형 · 빨강 삼각형),
    1 ~ 3 = 다른 색 · 모양 판을 원래 판 바로 앞에 띄움 (gz service create — 월드 파일은 안 고침), 끝나면 지움
  - OUT/img/NNN.png · OUT/meta.jsonl
"""
import argparse
import json
import math
import os
import subprocess
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

TPH = os.path.expanduser('~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang')
CAM = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
ODOM = '/wamv/sensors/position/ground_truth_odometry'
QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
CAM_X = 1.0                    # 카메라가 선체 중심 앞으로 [m] (URDF 0.95 + 0.03 + 0.02)
HFOV = 80.0
#  월드 좌표 (ENU: 동, 북) — haeyangnuri.sdf
PLATE_Y = 29.38
BAY_X = [-8.6, 0.0, 8.6]
SETS = [  # 서 → 동 (베이 1 · 2 · 3)
    [('파랑', '네모'), ('초록', '원형'), ('빨강', '삼각형')],      # 0 월드 그대로
    [('노랑', '원형'), ('빨강', '네모'), ('파랑', '삼각형')],
    [('주황', '삼각형'), ('노랑', '네모'), ('초록', '원형')],
    [('빨강', '원형'), ('주황', '네모'), ('초록', '삼각형')],
]
RGB = {'빨강': (0.9, 0.05, 0.05), '초록': (0.05, 0.6, 0.15), '파랑': (0.05, 0.15, 0.85),
       '노랑': (0.95, 0.85, 0.05), '주황': (1.0, 0.5, 0.0)}
BUOYS = [('search_red', '빨강', -31.0, 28.0), ('search_green', '초록', -57.0, 23.0), ('search_yellow', '노랑', -42.0, 7.0),
         ('gate1_red', '빨강', 4.5, -26.0), ('gate1_green', '초록', -4.5, -26.0), ('gate2_red', '빨강', 7.1, -20.5),
         ('gate2_green', '초록', -1.9, -20.5), ('gate3_red', '빨강', 7.1, -15.0), ('gate3_green', '초록', -1.9, -15.0),
         ('gate4_red', '빨강', 4.5, -9.5), ('gate4_green', '초록', -4.5, -9.5), ('gate5_red', '빨강', 1.9, -4.0),
         ('gate5_green', '초록', -7.1, -4.0), ('gate6_red', '빨강', 1.9, 1.5), ('gate6_green', '초록', -7.1, 1.5),
         ('wp1_buoy', '주황', 0.0, 10.0), ('wp2_buoy', '주황', -20.0, -14.0)]


def poses_dock():
    P = [(-3.4, 7.4, 90 - 5.3), (3.4, 7.4, 90 + 5.3), (-3.4, 7.4, 90 - 13.9), (3.4, 7.4, 90 + 13.9),
         (0.0, 17.0, 90), (-4.0, 12.0, 90), (4.0, 12.0, 90), (0.0, 12.0, 90),
         (-4.0, 19.0, 95), (4.0, 19.0, 85), (-6.0, 15.0, 75), (6.0, 15.0, 105)]
    return [('dock', e, n, y) for e, n, y in P]


def poses_search():
    out = []
    for name, _, bx, by in BUOYS[:3]:
        for d in (10.0, 20.0, 30.0):
            h = math.radians(-60.0)                     # 남동쪽에서 다가가는 방향 (북서쪽을 봄 → 바다 배경)
            ex, ey = bx - d * math.cos(h + math.pi), by - d * math.sin(h + math.pi)
            look = math.degrees(math.atan2(by - ey, bx - ex))
            for off in (0.0, 20.0, -20.0):
                out.append(('search', ex, ey, look + off))
    return out


def poses_neg():
    return [('neg', 0.0, -32.0, 90), ('neg', 0.0, -20.0, 90), ('neg', -2.0, -12.0, 95), ('neg', 0.0, -32.0, -90),
            ('neg', -20.0, 0.0, 180)]


def sign_sdf(sset, name):
    """원래 판 바로 앞 (남쪽) 에 흰 판 + 도형 — 강의 make_haeyang_world.py 와 같은 꼴 (세모는 가로띠 쌓기)"""
    v = []
    y = PLATE_Y - 0.12
    for i, (col, shp) in enumerate(sset):
        x = BAY_X[i]
        r, g, b = RGB[col]
        mat = lambda r, g, b: (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
                               f'<emissive>{r * 0.3} {g * 0.3} {b * 0.3} 1</emissive></material>')
        v.append(f'<visual name="p{i}"><pose>{x} {y} 3.0 0 0 0</pose><geometry><box><size>1.9 0.06 1.9</size></box>'
                 f'</geometry>{mat(0.97, 0.97, 0.95)}</visual>')
        fy = y - 0.05
        if shp == '네모':
            parts = [(f'<box><size>1.0 0.04 1.0</size></box>', f'{x} {fy} 3.0 0 0 0')]
        elif shp == '원형':
            parts = [('<cylinder><radius>0.52</radius><length>0.04</length></cylinder>', f'{x} {fy} 3.0 1.5707963 0 0')]
        else:
            parts = []
            for k in range(10):
                w = 1.15 * (1.0 - (k + 0.5) / 10)
                parts.append((f'<box><size>{w:.3f} 0.04 0.100</size></box>', f'{x} {fy} {2.5 + (k + 0.5) * 0.1:.3f} 0 0 0'))
        for k, (geo, pose) in enumerate(parts):
            v.append(f'<visual name="s{i}_{k}"><pose>{pose}</pose><geometry>{geo}</geometry>{mat(r, g, b)}</visual>')
    return (f'<?xml version="1.0"?><sdf version="1.9"><model name="{name}"><static>true</static>'
            f'<link name="l">{"".join(v)}</link></model></sdf>')


def gz(args):
    env = dict(os.environ, GZ_PARTITION=os.environ.get('GZ_PARTITION', 'hy1'))
    return subprocess.run(['gz', 'service'] + args, capture_output=True, text=True, env=env, timeout=15).stdout


def spawn(path, name):
    gz(['-s', '/world/haeyangnuri/create', '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000', '--req', f'sdf_filename: "{path}" name: "{name}" allow_renaming: false'])


def remove(name):
    gz(['-s', '/world/haeyangnuri/remove', '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
        '--timeout', '5000', '--req', f'name: "{name}" type: MODEL'])


def goto(e, n, yaw):
    subprocess.run(['bash', 'goto.sh', '--', f'{e:.2f}', f'{n:.2f}', f'{yaw:.1f}'], cwd=TPH,
                   capture_output=True, timeout=30)


def truth(px, py, yaw, sset):
    """화각 안 물체 목록 — 카메라 위치 기준 상대방위 (우현 +)"""
    cx, cy = px + CAM_X * math.cos(yaw), py + CAM_X * math.sin(yaw)
    objs = []
    cand = [('placard', f'bay{i + 1}', c, s, BAY_X[i], PLATE_Y) for i, (c, s) in enumerate(sset)]
    cand += [('buoy', nm, c, None, bx, by) for nm, c, bx, by in BUOYS]
    for kind, nm, col, shp, ox, oy in cand:
        dx, dy = ox - cx, oy - cy
        d = math.hypot(dx, dy)
        rel = math.degrees(math.atan2(dy, dx) - yaw)
        rel = (rel + 180) % 360 - 180
        bear = -rel                                   # ENU 왼쪽 + → 우현 +
        if abs(bear) <= HFOV / 2 - 1.0 and d <= 60.0:
            objs.append(dict(kind=kind, name=nm, color=col, shape=shp, bearing=round(bear, 2), dist=round(d, 2)))
    return objs


class Grab(Node):
    def __init__(self):
        super().__init__('tp_vlm_capture')
        self.br = CvBridge()
        self.img = None
        self.odom = None
        self.create_subscription(Image, CAM, lambda m: setattr(self, 'img', m), QOS)
        self.create_subscription(Odometry, ODOM, lambda m: setattr(self, 'odom', m), QOS)

    def fresh(self, wait=2.5):
        t0 = time.time()
        self.img = self.odom = None
        while time.time() - t0 < wait or self.img is None or self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > 15:
                break
        return self.img, self.odom


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--sets', default='0,1,2,3')
    ap.add_argument('--only', default='')
    ap.add_argument('--limit', type=int, default=0, help='구간마다 처음 N 자세만 (시험용)')
    a = ap.parse_args()
    os.makedirs(os.path.join(a.out, 'img'), exist_ok=True)
    rclpy.init()
    g = Grab()
    meta = open(os.path.join(a.out, 'meta.jsonl'), 'a', encoding='utf-8')
    k = len(os.listdir(os.path.join(a.out, 'img')))
    jobs = []
    for si in [int(x) for x in a.sets.split(',')]:
        if a.only in ('', 'dock'):
            jobs.append((si, poses_dock()))
        if si == 0 and a.only in ('', 'search'):
            jobs.append((0, poses_search()))
        if si == 0 and a.only in ('', 'neg'):
            jobs.append((0, poses_neg()))
    for si, poses in jobs:
        name = f'vlm_signs_{si}'
        if si > 0:
            path = f'/tmp/{name}.sdf'
            open(path, 'w').write(sign_sdf(SETS[si], name))
            spawn(path, name)
            time.sleep(2.0)
        for cat, e, n, yaw in (poses[:a.limit] if a.limit else poses):
            goto(e, n, yaw)
            im, od = g.fresh()
            if im is None or od is None:
                print('놓침', cat, e, n, yaw, flush=True)
                continue
            p = od.pose.pose
            q = p.orientation
            yw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            bgr = g.br.imgmsg_to_cv2(im, desired_encoding='bgr8')
            fn = f'{k:03d}.png'
            cv2.imwrite(os.path.join(a.out, 'img', fn), bgr)
            rec = dict(file=fn, cat=cat, set=si, signs=SETS[si], cmd=[e, n, yaw],
                       pose=[round(p.position.x, 3), round(p.position.y, 3), round(math.degrees(yw), 2)],
                       objects=truth(p.position.x, p.position.y, yw, SETS[si]))
            meta.write(json.dumps(rec, ensure_ascii=False) + '\n'); meta.flush()
            print(fn, cat, si, len(rec['objects']), flush=True)
            k += 1
        if si > 0:
            remove(name)
            time.sleep(1.0)
    g.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
