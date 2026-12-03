#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""采样 /Odometry，给出静止位姿稳定性基线（仅作参考，不能证明时间对齐）。"""
import sys
import time
import statistics
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
rclpy.init()
n = Node('pose_stability_probe')
rec = []


def cb(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    p = m.pose.pose.position
    rec.append((t, p.x, p.y, p.z))


n.create_subscription(Odometry, '/Odometry', cb, 10)
end = time.time() + DUR
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.05)
n.destroy_node()
rclpy.shutdown()

print('=' * 66)
print('/Odometry 静止稳定性基线 (%.0f s)' % DUR)
print('=' * 66)
if len(rec) < 20:
    print('样本不足: %d' % len(rec))
    sys.exit(2)

ts = [r[0] for r in rec]
span = ts[-1] - ts[0]
print('样本数 = %d   平均频率 = %.3f Hz' % (len(rec), (len(rec) - 1) / span))
print('时间戳倒退 = %d' % sum(1 for a, b in zip(ts, ts[1:]) if b < a))


def slope(vals):
    t0 = ts[0]
    xs = [t - t0 for t in ts]
    mx, my = statistics.mean(xs), statistics.mean(vals)
    den = sum((x - mx) ** 2 for x in xs)
    return sum((x - mx) * (y - my) for x, y in zip(xs, vals)) / den if den else 0.0


for i, ax in enumerate('xyz', start=1):
    v = [r[i] for r in rec]
    print('  %s: 首=%+.4f 末=%+.4f  Δ=%+.4f m  std=%.4f m  斜率=%.3f mm/s'
          % (ax, v[0], v[-1], v[-1] - v[0], statistics.pstdev(v), slope(v) * 1000))

d3 = math.sqrt(sum((rec[-1][i] - rec[0][i]) ** 2 for i in (1, 2, 3)))
print('  3D 首末位移 = %.4f m' % d3)
print()
print('注意: 静止位姿稳定不能证明时间戳对齐（本文第 8 章：静止会掩盖一切问题）。')
print('=' * 66)
