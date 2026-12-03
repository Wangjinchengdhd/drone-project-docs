#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
基于 rosbag2 录制包的离线时间戳对齐分析。

为什么用 bag 而不是实时订阅：
  Python rclpy 单线程订阅大点云(每帧约 400KB)会被反序列化阻塞，队列积压，
  导致「收到时刻」被人为推迟，测出的 d_imu/d_lidar 全是假延迟。
  rosbag2 由 C++ 在消息到达时记录 timestamp，且不反序列化，能完整保留
  200Hz IMU 与 10Hz 点云。

bag 里 messages.timestamp = 接收时刻(纳秒)；
消息 header.stamp = 传感器时间标签，用 CDR 头部直接解析，
并用 rclpy 标准反序列化对若干条做交叉校验。

用法: python3 analyze_ts_bag.py '<bag_dir>/*.db3' <配置里的 OFFSET>

⚠️ 重要（2026-11-23 补注）：本脚本的判据 [1][2][3] 基于 2026-11-20 上午
"两路时间戳存在 0.69 s 时钟差、需按残差最小化求补偿"的旧假设，该假设当天
即被「去畸变可行性」判据推翻：两路 header.stamp 同为 epoch 绝对时间，
正确补偿量恒为 0，所谓 0.69 s 是 Python 回调积压造成的测量伪影。
因此本脚本对当前 OFFSET=0 的配置会输出 FAIL，属于过时判据造成的假阴性，
**不代表时间戳未对齐**。判定请以 calib_ts_offset_bag.py / check_deskew.py
为准（每帧扫描窗口内可用 IMU 条数），本脚本仅保留作历史对账与频率/倒退检查。
"""
import sys
import glob
import sqlite3
import struct
import math
import statistics
import bisect

BAG_GLOB = sys.argv[1]
OFF_CFG = float(sys.argv[2])
FRAME_LEN = 0.100  # MID360S 一帧扫描约 100 ms


def cdr_stamp(data):
    """从 CDR 序列化消息头部直接取 header.stamp.sec / nanosec。"""
    if len(data) < 12:
        return None
    endian = '<' if data[1] == 1 else '>'
    sec, nsec = struct.unpack_from(endian + 'iI', data, 4)
    return sec + nsec * 1e-9


def pct(a, p):
    if not a:
        return float('nan')
    s = sorted(a)
    k = (len(s) - 1) * p
    f, c = math.floor(k), math.ceil(k)
    return s[f] if f == c else s[f] * (c - k) + s[c] * (k - f)


def collect(paths):
    imu, lid = [], []
    for p in paths:
        con = sqlite3.connect(p)
        cur = con.cursor()
        tmap = dict(cur.execute("SELECT id, name FROM topics").fetchall())
        for tid, ts, data in cur.execute(
                "SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp"):
            s = cdr_stamp(data)
            if s is None:
                continue
            recv = ts * 1e-9
            name = tmap.get(tid, '')
            if name == '/livox/imu':
                imu.append((recv, s))
            elif name == '/livox/lidar':
                lid.append((recv, s))
        con.close()
    imu.sort()
    lid.sort()
    return imu, lid


def validate(path):
    """用标准反序列化校验 CDR 头解析是否正确。"""
    try:
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Imu
        from livox_ros_driver2.msg import CustomMsg
    except Exception as e:
        return 'SKIP (无法导入 ROS 消息类型: %s)' % e
    con = sqlite3.connect(path)
    cur = con.cursor()
    tmap = dict(cur.execute("SELECT id, name FROM topics").fetchall())
    n, maxerr = 0, 0.0
    for tid, ts, data in cur.execute(
            "SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp LIMIT 60"):
        name = tmap.get(tid, '')
        if name == '/livox/imu':
            cls = Imu
        elif name == '/livox/lidar':
            cls = CustomMsg
        else:
            continue
        m = deserialize_message(data, cls)
        ref = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        err = abs(cdr_stamp(data) - ref)
        maxerr = max(maxerr, err)
        n += 1
        if err > 1e-6:
            con.close()
            return 'FAILED  (第 %d 条误差 %.9f s)' % (n, err)
    con.close()
    return 'PASS  (%d 条交叉校验, 最大误差 %.9f s)' % (n, maxerr)


def main():
    paths = sorted(glob.glob(BAG_GLOB))
    if not paths:
        print('未找到 bag 分片: %s' % BAG_GLOB)
        return 2
    print('=' * 74)
    print('时间戳对齐 · 基于 rosbag2 的离线验证报告')
    print('=' * 74)
    print('数据源 : %d 个分片  (%s ...)' % (len(paths), paths[0]))
    print('配置值 : time_offset_lidar_to_imu = %.6f s' % OFF_CFG)
    print('CDR 头解析校验 : %s' % validate(paths[0]))

    imu, lid = collect(paths)
    if len(imu) < 200 or len(lid) < 50:
        print('样本不足 imu=%d lidar=%d' % (len(imu), len(lid)))
        return 2

    span = max(r for r, s in imu + lid) - min(r for r, s in imu + lid)
    print()
    print('[0] 录包完整性')
    print('    IMU   = %6d 条  -> %.2f Hz  (期望 200)' % (len(imu), len(imu) / span))
    print('    点云  = %6d 帧  -> %.3f Hz  (期望 10)' % (len(lid), len(lid) / span))
    print('    时间跨度 = %.2f s' % span)

    # ---------- [1] 独立复测 ----------
    di = statistics.median([s - r for r, s in imu])
    dl = statistics.median([s - r for r, s in lid])
    off_meas = di - dl
    print()
    print('[1] 独立复测两块表的基准差')
    print('    d_imu           = %+.6f s   (期望约 -0.023)' % di)
    print('    d_lidar         = %+.6f s   (期望约 -0.715)' % dl)
    print('    OFFSET_measured = %+.6f s' % off_meas)
    print('    OFFSET_config   = %+.6f s' % OFF_CFG)
    print('    |Δ|             = %.6f s  (%.2f ms)' % (abs(off_meas - OFF_CFG),
                                                        abs(off_meas - OFF_CFG) * 1000))
    print('    配置值非零      = %s' % ('是' if abs(OFF_CFG) > 0.05 else '否 <-- 假对齐特征'))

    # ---------- 配对：每帧点云 + 该接收时刻之前的最后一条 IMU ----------
    recvs = [r for r, s in imu]
    pairs = []
    for rl, sl in lid:
        k = bisect.bisect_right(recvs, rl) - 1
        if k >= 0:
            pairs.append((sl, imu[k][1]))

    # ---------- [2] 逐帧配对残差 ----------
    def resid_med(off):
        return statistics.median([(s_i - off) - sl for sl, s_i in pairs])

    res_cfg, res_zero = resid_med(OFF_CFG), resid_med(0.0)
    res_all = [(s_i - OFF_CFG) - sl for sl, s_i in pairs]
    print()
    print('[2] 逐帧配对残差 = (IMU标签 - OFFSET) - 点云帧头标签')
    print('    当前配置   : 中位数 %+.6f s | 标准差 %.6f s | P5 %+.6f / P95 %+.6f'
          % (res_cfg, statistics.pstdev(res_all), pct(res_all, .05), pct(res_all, .95)))
    print('    [对照] OFFSET=0 : 中位数 %+.6f s  <-- 两路标签仍差约 0.69 s' % res_zero)

    # ---------- [3] IMU 相对帧尾的领先量 ----------
    def gap_med(off):
        return statistics.median([(s_i - off) - (sl + FRAME_LEN)
                                  for sl, s_i in pairs])

    gap_cfg, gap_zero = gap_med(OFF_CFG), gap_med(0.0)
    print()
    print('[3] IMU 相对帧尾领先量 gap = (IMU标签-OFFSET) - (帧头+100ms)')
    print('    当前配置 : %+.6f s' % gap_cfg)
    print('    [对照] OFFSET=0 : %+.6f s  <-- 老 fork 靠这个异常领先跑满 10Hz' % gap_zero)
    print('    补偿量把领先拉回了 %.6f s' % (gap_zero - gap_cfg))
    print()
    print('    OFFSET 扫描 (残差中位数过零点 = 两路标签最吻合的补偿量):')
    scan = []
    x = 0.0
    while x <= 0.900001:
        scan.append((x, resid_med(x)))
        x += 0.05
    for off, r in scan:
        mark = '   <== 当前配置' if abs(off - OFF_CFG) < 0.026 else ''
        bar = '+' * min(30, int(abs(r) * 20))
        print('      OFFSET=%.2f  残差中位数=%+.4f s  %s%s' % (off, r, bar, mark))
    best = min(scan, key=lambda t: abs(t[1]))
    print('    数值最优 OFFSET ≈ %.2f s' % best[0])

    # ---------- [4] 时间戳质量 ----------
    imu_stamps = [s for r, s in imu]
    lid_stamps = [s for r, s in lid]
    inv = lambda seq: sum(1 for a, b in zip(seq, seq[1:]) if b < a)
    dt = [b - a for a, b in zip(lid_stamps, lid_stamps[1:])]
    print()
    print('[4] 时间戳质量')
    print('    IMU 标签倒退 = %d / %d' % (inv(imu_stamps), len(imu_stamps)))
    print('    点云标签倒退 = %d / %d' % (inv(lid_stamps), len(lid_stamps)))
    print('    点云帧间隔   = %.4f s (P5 %.4f / P95 %.4f)'
          % (statistics.median(dt), pct(dt, .05), pct(dt, .95)))

    # ---------- [5] 判定 ----------
    ok0 = (len(imu) / span) > 150 and (len(lid) / span) > 8
    ok1 = abs(off_meas - OFF_CFG) < 0.020
    ok2 = abs(res_cfg) < 0.020
    ok3 = abs(res_zero) > 0.30 and abs(best[0] - OFF_CFG) <= 0.06
    ok4 = inv(imu_stamps) == 0 and inv(lid_stamps) == 0
    print()
    print('[5] 静态证据判定')
    print('    ⚠️ 注: 判据 [1][2][3] 基于已推翻的「0.69s 时钟差」旧模型，仅作历史对账；')
    print('         当前是否对齐请用 calib_ts_offset_bag.py / check_deskew.py 判定')
    print('    %s  [0] 录包完整，IMU≈200Hz / 点云≈10Hz' % ('PASS' if ok0 else 'FAIL'))
    print('    %s  [1] 配置补偿量 == 独立实测值 (|Δ| < 20 ms)' % ('PASS' if ok1 else 'FAIL'))
    print('    %s  [2] 补偿后两路标签重合 (|残差中位数| < 20 ms)' % ('PASS' if ok2 else 'FAIL'))
    print('    %s  [3] 扫描最优 OFFSET 落在配置值附近，且 OFFSET=0 时残差确为 +0.6s 级' % ('PASS' if ok3 else 'FAIL'))
    print('    %s  [4] 两路时间戳单调无倒退' % ('PASS' if ok4 else 'FAIL'))
    print()
    print('    结论 : %s' % ('静态证据支持「时间基准已真正对齐」'
                              if all([ok0, ok1, ok2, ok3, ok4]) else '静态证据不足，需排查'))
    print('    局限 : 静态判据只能证明「两块表已对上」，不能证明动态去畸变质量；')
    print('           整机动起来看点云重影 / 轨迹闭合，才是最终判据。')
    print('=' * 74)
    return 0 if all([ok0, ok1, ok2, ok3, ok4]) else 1


if __name__ == '__main__':
    sys.exit(main())
