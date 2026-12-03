#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
可靠的时间戳补偿量标定（rosbag2 录包 + 离线「去畸变可行性」扫描）。

背景：旧的 calib_ts_offset.py 用 rclpy.spin_once 单线程实时订阅
200Hz IMU + 10Hz 大点云(每帧约 400KB)，回调积压使 recv 严重滞后，
把「点云管线延迟」误当成「两块表的时钟差」，曾凭空测出 0.69s 写入
配置，反而破坏了本来就对齐的时间戳。

本脚本不依赖任何时钟模型，直接用功能判据：
  对候选 OFFSET，统计「点云帧处理时刻已到达、且 (IMU标签-OFFSET)
  落在 [帧头, 帧头+100ms] 窗口内」的 IMU 条数。
  能让每帧拿到最多 IMU（约 20 条 @200Hz）的 OFFSET 即为正确值。

附带完整性校验，任一失败即非零退出 —— 调用方必须拒绝启动。

用法: python3 calib_ts_offset_bag.py '<bag_dir>/*.db3'
输出: OFFSET=<value>   （供 start_slam.sh 解析）
"""
import sys
import glob
import sqlite3
import struct
import bisect
import statistics

FRAME_LEN = 0.100


def hdr(data):
    e = '<' if data[1] == 1 else '>'
    sec, nsec = struct.unpack_from(e + 'iI', data, 4)
    return sec + nsec * 1e-9


def load(pattern):
    paths = sorted(glob.glob(pattern))
    if not paths:
        raise RuntimeError('未找到 bag 分片')
    imu, lid = [], []
    for p in paths:
        con = sqlite3.connect(p)
        cur = con.cursor()
        tmap = dict(cur.execute("SELECT id,name FROM topics").fetchall())
        ids = {v: k for k, v in tmap.items()}
        if '/livox/imu' not in ids or '/livox/lidar' not in ids:
            con.close()
            raise RuntimeError('bag 缺少所需话题')
        for ts, d in cur.execute(
                "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
                (ids['/livox/imu'],)):
            imu.append((ts * 1e-9, hdr(d)))
        for ts, d in cur.execute(
                "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
                (ids['/livox/lidar'],)):
            lid.append((ts * 1e-9, hdr(d)))
        con.close()
    imu.sort()
    lid.sort()
    return imu, lid


def main():
    imu, lid = load(sys.argv[1])
    if len(imu) < 100 or len(lid) < 20:
        print('ERROR 样本不足 imu=%d lidar=%d' % (len(imu), len(lid)))
        return 2
    t0 = min(r for r, s in imu + lid)
    t1 = max(r for r, s in imu + lid)
    span = t1 - t0
    ei, el = 200 * span, 10 * span
    print('imu_n=%d/%.0f (%.1f%%)  lidar_n=%d/%.0f (%.1f%%)  span=%.2fs'
          % (len(imu), ei, 100 * len(imu) / ei,
             len(lid), el, 100 * len(lid) / el, span))
    if len(imu) < 0.8 * ei or len(lid) < 0.8 * el:
        print('ERROR 录包不完整，拒绝标定（避免用失真数据写配置）')
        return 2

    di = statistics.median([s - r for r, s in imu])
    dl = statistics.median([s - r for r, s in lid])
    print('d_imu=%+.6f  d_lidar=%+.6f  d_imu-d_lidar=%+.6f (管线延迟差，非时钟差)'
          % (di, dl, di - dl))

    # 均匀抽样若干帧做扫描，保证启动速度
    step_frame = max(1, len(lid) // 300)
    sample = lid[::step_frame]

    by_stamp = sorted((s, r) for r, s in imu)
    stamps = [s for s, r in by_stamp]

    def score(off):
        cnt = []
        for rl, sl in sample:
            lo, hi = sl + off, sl + off + FRAME_LEN
            i = bisect.bisect_left(stamps, lo)
            j = bisect.bisect_right(stamps, hi)
            cnt.append(sum(1 for s, r in by_stamp[i:j] if r <= rl))
        return statistics.median(cnt), sum(1 for c in cnt if c == 0)

    best = None
    k = 0
    while k <= 50:                      # OFFSET 0.00 ~ 1.00, 步长 0.02
        off = k * 0.02
        med, zero = score(off)
        # 优先「每帧可用 IMU 最多」，平局取更小的 OFFSET
        if best is None or med > best[1] or (med == best[1] and off < best[0]):
            best = (off, med, zero)
        k += 1
    print('扫描: 最优 OFFSET=%.2f  每帧可用IMU中位数=%.1f  零覆盖帧=%d/%d'
          % (best[0], best[1], best[2], len(sample)))

    if best[1] < 10:
        print('ERROR 任何 OFFSET 都无法让去畸变拿到足够 IMU，拒绝启动')
        return 2
    if best[0] > 1.0:
        print('ERROR 最优 OFFSET>1s，时间戳模式异常，需人工检查，拒绝启动')
        return 2
    print('OFFSET=%.2f' % best[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
