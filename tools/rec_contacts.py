#!/usr/bin/env python3
"""rec_contacts.py OUT.csv [SECONDS] — 가제보 /vrx/contacts 를 받아 접촉을 기록한다.

배가 무엇과 닿았는지(상대 충돌체 이름)와 시각을 한 줄씩 CSV 로 남기고,
끝날 때 상대별 접촉 메시지 수와 처음·마지막 시각을 요약한다.
(요구조건: 접촉 1 회당 벌점 30 s · 장애물 접촉 1 회당 −3 점)
"""
import csv
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts


class Rec(Node):
    def __init__(self, path):
        super().__init__('tp_contact_recorder')
        #  줄 단위로 바로 쓴다 — 밖에서 kill 로 끝내면 버퍼가 사라져 접촉이 없는 것처럼 보였다 (2026-11-30)
        self.f = open(path, 'w', newline='', buffering=1)
        self.w = csv.writer(self.f)
        self.w.writerow(['t_sim', 'a', 'b'])
        self.summary = {}
        self.create_subscription(Contacts, '/vrx/contacts', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for c in msg.contacts:
            a, b = c.collision1.name, c.collision2.name
            other = b if 'wamv' in a else a
            self.w.writerow([f'{t:.2f}', a, b])
            s = self.summary.setdefault(other, [0, t, t])
            s[0] += 1
            s[2] = t


def main():
    path = sys.argv[1]
    dur = float(sys.argv[2]) if len(sys.argv) > 2 else 1e9
    rclpy.init()
    n = Rec(path)
    t0 = time.time()
    try:
        while time.time() - t0 < dur:
            rclpy.spin_once(n, timeout_sec=0.2)
    except Exception:   # KeyboardInterrupt · rclpy 가 신호로 문맥을 닫을 때 (ExternalShutdownException)
        pass
    except KeyboardInterrupt:
        pass
    n.f.close()
    print(f'contacts: {sum(v[0] for v in n.summary.values())} msgs, {len(n.summary)} objects')
    for k, (cnt, a, b) in sorted(n.summary.items(), key=lambda kv: kv[1][1]):
        print(f'  {k:60s} {cnt:6d}  t {a:7.1f} ~ {b:7.1f}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
