#!/usr/bin/env python3
"""스캔 시각의 TF(odom→laser) 가 제때 있는지 측정한다(장애물 인식 지연 진단, 2026-12-02).
race_driver/local_planner 는 스캔 시각 TF 를 0.05 s 안에 못 찾으면 그 스캔을 장애물 인식에서 버린다.
  python3 scripts/real/check_scan_tf.py [--sec 10] [--frame odom]
출력: 스캔 수, 0.05 s 안에 TF 찾은 비율, 스캔 지연(수신 시각 − stamp), 스캔 stamp − 최신 TF 시각
"""
import argparse
import threading
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

ap = argparse.ArgumentParser()
ap.add_argument('--sec', type=float, default=10.0)
ap.add_argument('--frame', default='odom')
ap.add_argument('--scan', default='/scan')
a = ap.parse_args()

rclpy.init()
node = rclpy.create_node('check_scan_tf')
buf = Buffer(cache_time=Duration(seconds=10))
TransformListener(buf, node, spin_thread=True)
q = []
lock = threading.Lock()


def on_scan(m):
    with lock:
        q.append((time.time(), m.header.stamp, m.header.frame_id))


node.create_subscription(LaserScan, a.scan, on_scan, qos_profile_sensor_data)
th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
th.start()
time.sleep(1.0)
with lock:
    q.clear()
ok = 0
n = 0
lag, ahead, wait = [], [], []
t_end = time.time() + a.sec
while time.time() < t_end:
    with lock:
        item = q.pop(0) if q else None
    if item is None:
        time.sleep(0.005)
        continue
    trecv, st, fr = item
    n += 1
    ts = st.sec + st.nanosec * 1e-9
    lag.append(trecv - ts)
    try:
        lt = buf.lookup_transform(a.frame, fr, Time())
        tl = lt.header.stamp.sec + lt.header.stamp.nanosec * 1e-9
        ahead.append(ts - tl)
    except Exception:
        pass
    t0 = time.time()
    try:
        buf.lookup_transform(a.frame, fr, Time.from_msg(st), timeout=Duration(seconds=0.05))
        ok += 1
        wait.append(time.time() - t0)
    except Exception:
        pass


def s(v):
    if not v:
        return '-'
    v = np.array(v)
    return f'중앙 {np.median(v)*1000:.0f} ms, 90% {np.percentile(v, 90)*1000:.0f} ms, 최대 {v.max()*1000:.0f} ms'


print(f'스캔 {n}개, 스캔 시각 TF 찾음(0.05 s 안) {ok}개 = {100*ok/max(n,1):.0f} %  (낮으면 장애물 인식에서 그만큼 버려짐)')
print(f'스캔 지연(수신 − stamp): {s(lag)}')
print(f'스캔 stamp − 최신 TF: {s(ahead)}  (+ 면 TF 가 스캔보다 늦게 옴)')
print(f'찾은 경우 대기: {s(wait)}')
rclpy.shutdown()
