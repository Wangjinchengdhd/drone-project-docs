#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""打印 bag 里 IMU / 点云的原始时间戳绝对值，确认两路时钟的量级与来源。

用法: python3 diag_ts_raw.py ['<bag_dir>/*.db3']
默认路径为 2026-11-20 的历史录包；复验时请显式传入新录包路径。
"""
import sqlite3
import struct
import glob
import bisect
import sys

PATTERN = sys.argv[1] if len(sys.argv) > 1 else '/tmp/ts_verify_bag/*.db3'
paths = sorted(glob.glob(PATTERN))
if not paths:
    raise SystemExit('未找到录包分片: %s' % PATTERN)
p = paths[0]
con = sqlite3.connect(p)
cur = con.cursor()
tmap = dict(cur.execute("SELECT id, name FROM topics").fetchall())
ids = {v: k for k, v in tmap.items()}
print('分片: %s   topics=%s' % (p, tmap))


def hdr(data):
    endian = '<' if data[1] == 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', data, 4)
    return sec, nsec, sec + nsec * 1e-9


for name in ['/livox/imu', '/livox/lidar']:
    tid = ids[name]
    print()
    print('--- %s (前 4 条) ---' % name)
    for ts, data in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 4",
            (tid,)):
        sec, nsec, stamp = hdr(data)
        print('  recv_ns=%d  header.stamp=%d.%09d  d=stamp-recv=%+.6f s  cdr=%s'
              % (ts, sec, nsec, stamp - ts * 1e-9, data[:4].hex()))

# 取一小段，展示同一接收时刻两路标签的绝对差
imu = []
lid = []
for ts, data in cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 400",
        (ids['/livox/imu'],)):
    imu.append((ts * 1e-9, hdr(data)[2]))
for ts, data in cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 40",
        (ids['/livox/lidar'],)):
    lid.append((ts * 1e-9, hdr(data)[2]))
irecv = [r for r, s in imu]
print()
print('--- 同一接收时刻的两路标签 ---')
for rl, sl in lid[:6]:
    k = bisect.bisect_right(irecv, rl) - 1
    if k < 0:
        continue
    ri, si = imu[k]
    print('  点云 recv=%.6f stamp=%.6f  |  IMU recv=%.6f stamp=%.6f  |  IMU-点云=%+.6f s'
          % (rl, sl, ri, si, si - sl))
con.close()
