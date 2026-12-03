#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
决定性判据：去畸变可行性。

FAST-LIO 处理一帧点云时，只能用「此刻已经到达」的 IMU 数据。
设点云帧处理时刻 = recv_lidar，帧扫描窗口(标签) = [sl, sl+0.1]。
若把 IMU 标签减去 OFFSET，则窗口内可用的 IMU 需满足：
    (stamp_imu - OFFSET) in [sl, sl+0.1]   且   recv_imu <= recv_lidar
统计每帧这样的 IMU 条数：>=10 说明能正常逐点去畸变，0 说明该补偿量下
FAST-LIO 根本拿不到对应时段的 IMU。

用法: python3 check_deskew.py <配置里的 OFFSET>
"""
import sys
import glob
import sqlite3
import struct
import bisect
import statistics

OFF_CFG = float(sys.argv[1])
PATTERN = sys.argv[2] if len(sys.argv) > 2 else '/tmp/ts_verify_bag/*.db3'
FRAME_LEN = 0.100


def hdr(data):
    e = '<' if data[1] == 1 else '>'
    sec, nsec = struct.unpack_from(e + 'iI', data, 4)
    return sec + nsec * 1e-9


imu, lid = [], []
for p in sorted(glob.glob(PATTERN)):
    con = sqlite3.connect(p)
    cur = con.cursor()
    tmap = dict(cur.execute("SELECT id, name FROM topics").fetchall())
    ids = {v: k for k, v in tmap.items()}
    for ts, data in cur.execute(
            "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (ids['/livox/imu'],)):
        imu.append((ts * 1e-9, hdr(data)))       # (recv, stamp)
    for ts, data in cur.execute(
            "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (ids['/livox/lidar'],)):
        lid.append((ts * 1e-9, hdr(data)))
    con.close()
imu.sort()
lid.sort()

by_stamp = sorted((s, r) for r, s in imu)   # (stamp, recv)
stamps = [s for s, r in by_stamp]


def avail(off):
    counts = []
    for rl, sl in lid:
        lo, hi = sl + off, sl + off + FRAME_LEN
        i = bisect.bisect_left(stamps, lo)
        j = bisect.bisect_right(stamps, hi)
        counts.append(sum(1 for s, r in by_stamp[i:j] if r <= rl))
    return (statistics.median(counts),
            sum(1 for c in counts if c == 0), len(counts),
            min(counts), max(counts))


print('=' * 74)
print('去畸变可行性判据 · 不同 OFFSET 下每帧扫描窗口的可用 IMU 数')
print('=' * 74)
print('判据: 点云帧处理时刻已到达, 且 (IMU标签-OFFSET) 落在 [帧头, 帧头+100ms]')
print('      >=10 条 = 能逐点去畸变;  0 条 = 拿不到对应时段的 IMU')
print()
print('%-12s %10s %14s %8s %8s' % ('OFFSET(s)', '中位数', '零覆盖帧', 'min', 'max'))
for off in [0.0, 0.05, 0.10, 0.113718, 0.20, 0.30, 0.40, 0.50, 0.60,
            OFF_CFG, 0.75, 0.80]:
    med, zero, n, mn, mx = avail(off)
    tag = '  <== 当前配置' if abs(off - OFF_CFG) < 1e-6 else ''
    print('%-12.6f %10.1f %8d/%-5d %8d %8d%s'
          % (off, med, zero, n, mn, mx, tag))
print()
print('说明: 期望约 20 条 (200Hz x 0.1s)。')
print('=' * 74)
