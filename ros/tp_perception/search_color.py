#!/usr/bin/env python3
"""search_color.py — 탐색 부표 색 판정 노드 (P2).

카메라 영상에서 빨강·초록·노랑 덩어리를 찾아 **가장 큰 것 하나**의
  색 코드 · 선수 기준 상대방위 · 면적
을 geometry_msgs/Point 로 발행한다. 선회 방향을 정하는 것은 Simulink(SearchDir) 다.
이 노드는 지령을 만들지 않는다 — 인지만 한다 (요구조건 C2).

  발행  /tp/search/blob   geometry_msgs/Point
          x = 색 코드  (0 없음 · 1 빨강 · 2 초록 · 3 노랑)
          y = 상대방위 [deg]  (선수 0, 우현 +)
          z = 면적 [px]
  구독  /wamv/sensors/cameras/front_camera_sensor/image_raw · camera_info

색 범위 · 덩어리 찾기 · 방위 식은 강의 제공 TP_vrx_lite/tp_percep.py 와 같다 (아래 COLORS 는 그 사본).
가장 큰 덩어리를 고르는 규칙은 TP_vrx_lite/see_search.py 와 같다.

  python3 search_color.py [--rate 5] [--min-area 150] [--log /tmp/search_color.csv]
"""
import argparse
import csv
import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
OUT = '/tp/search/blob'
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

#  OpenCV HSV (H 0~179). tp_percep.py COLORS 와 같은 값
COLORS = {
    1: ('red',    [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))]),
    2: ('green',  [((40, 60, 40), (85, 255, 255))]),
    3: ('yellow', [((22, 90, 90), (34, 255, 255))]),
}
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def largest_blob(hsv, ranges, min_area):
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in ranges:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        if best is None or a > best[0]:
            x, y, w, h = cv2.boundingRect(c)
            best = (a, x + w / 2.0, y + h / 2.0)
    return best


class SearchColor(Node):
    def __init__(self, a):
        super().__init__('tp_search_color')
        self.a = a
        self.br = CvBridge()
        self.img = None
        self.fx = None
        self.cx = None
        self.pub = self.create_publisher(Point, OUT, 10)
        self.create_subscription(Image, CAM_IMAGE, self.on_img, SENSOR_QOS)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_timer(1.0 / a.rate, self.tick)
        self.log = None
        if a.log:
            self.f = open(a.log, 'w', newline='')
            self.log = csv.writer(self.f)
            self.log.writerow(['t_wall', 'code', 'bearing_deg', 'area_px', 'red_px', 'green_px', 'yellow_px'])
        self.n = 0

    def on_img(self, m):
        self.img = m

    def on_info(self, m):
        #  fx 를 숫자로 적지 않고 camera_info 에서 읽는다 (해상도가 바뀌어도 방위가 맞게)
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def tick(self):
        if self.img is None or self.fx is None:
            return
        bgr = self.br.imgmsg_to_cv2(self.img, desired_encoding='bgr8')
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        found = {}
        for code, (_, ranges) in COLORS.items():
            b = largest_blob(hsv, ranges, self.a.min_area)
            if b is not None:
                found[code] = b
        msg = Point()
        if found:
            code = max(found, key=lambda k: found[k][0])
            area, u, _ = found[code]
            msg.x = float(code)
            msg.y = math.degrees(math.atan2(u - self.cx, self.fx))
            msg.z = float(area)
        self.pub.publish(msg)
        self.n += 1
        if self.log:
            px = [found[k][0] if k in found else 0 for k in (1, 2, 3)]
            self.log.writerow([f'{time.time():.2f}', int(msg.x), f'{msg.y:.2f}', f'{msg.z:.0f}'] +
                              [f'{v:.0f}' for v in px])
            if self.n % 25 == 0:
                self.f.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rate', type=float, default=5.0)
    ap.add_argument('--min-area', type=float, default=150.0)
    ap.add_argument('--log', default='')
    a = ap.parse_args()
    rclpy.init()
    n = SearchColor(a)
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
