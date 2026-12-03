#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
独立验证 LiDAR / IMU 时间戳是否真正对齐。

旁路订阅，纯只读：不启动、不停止、不修改任何运行中的进程或配置。

原理（依据《时间戳对齐完整分析》第 4/5/7 章）：
  * 点云 header.stamp 用雷达本地时钟，IMU header.stamp 用主机时钟，
    同一接收时刻两者标签天然相差 OFFSET。
  * FAST-LIO 在 IMU 回调里执行 stamp_imu -= OFFSET，把 IMU 拉回雷达时钟基准。
  * 假对齐（OFFSET=0）：IMU 标签异常领先点云帧尾约 0.6 s，
    老 fork 正是靠这个错误状态才跑满 10 Hz。
  * 真对齐（OFFSET=实测值）：补偿后 IMU 最新标签刚好落在帧尾附近。

判据：
  [1] 独立复测的 OFFSET 是否等于配置值（不是 0，也不是陈旧值）
  [2] 逐帧配对残差 (stamp_imu - OFFSET) - stamp_lidar 是否收敛到 0
  [3] IMU 相对帧尾的领先量 gap 是否从 +0.6 s 被拉回 0 附近，
      并扫描不同 OFFSET 找过零点，验证配置值确为最优补偿量
  [4] 两路时间戳单调、无倒退，帧间隔正常

用法: python3 verify_ts_align.py <采样秒数> <配置里的补偿量>
"""
import sys
import bisect
import math
import statistics

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
OFF_CFG = float(sys.argv[2])
FRAME_LEN = 0.100  # MID360S 一帧扫描约 100 ms


def stamp_s(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Probe(Node):
    def __init__(self):
        super().__init__('verify_ts_align')
        self.imu = []    # (recv, stamp)  单位秒
        self.lidar = []  # (recv, stamp)
        # 浅队列，避免排队造成假延迟
        self.create_subscription(Imu, '/livox/imu', self.imu_cb, 5)
        self.create_subscription(CustomMsg, '/livox/lidar', self.lidar_cb, 5)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def imu_cb(self, m):
        self.imu.append((self.now(), stamp_s(m)))

    def lidar_cb(self, m):
        self.lidar.append((self.now(), stamp_s(m)))


def pct(a, p):
    if not a:
        return float('nan')
    s = sorted(a)
    k = (len(s) - 1) * p
    f, c = math.floor(k), math.ceil(k)
    return s[f] if f == c else s[f] * (c - k) + s[c] * (k - f)


def main():
    rclpy.init()
    node = Probe()
    t_end = node.now() + DUR
    while rclpy.ok() and node.now() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    imu, lid = node.imu, node.lidar
    node.destroy_node()
    rclpy.shutdown()

    print('=' * 72)
    print('时间戳对齐 · 独立验证报告   (旁路只读采样 %.1f s)' % DUR)
    print('=' * 72)
    if len(imu) < 50 or len(lid) < 20:
        print('采样不足: imu=%d lidar=%d -> 无法判定' % (len(imu), len(lid)))
        return 2

    all_recv = [r for r, s in imu + lid]
    span = max(all_recv) - min(all_recv)
    print('[0] 样本量')
    print('    IMU   = %5d 条  (%.1f Hz, 期望 ~200)' % (len(imu), len(imu) / span))
    print('    点云  = %5d 帧  (%.2f Hz, 期望 ~10)' % (len(lid), len(lid) / span))
    print('    采样跨度 = %.2f s' % span)

    # ---------- [1] 独立复测两块表基准差 ----------
    di = statistics.median([s - r for r, s in imu])
    dl = statistics.median([s - r for r, s in lid])
    off_meas = di - dl
    print()
    print('[1] 独立复测时间基准差（与 start_slam.sh 同原理，但独立实现）')
    print('    d_imu          = %+.6f s   (IMU 标签 - 收到时刻)' % di)
    print('    d_lidar        = %+.6f s   (点云标签 - 收到时刻)' % dl)
    print('    OFFSET_measured = %+.6f s' % off_meas)
    print('    OFFSET_config   = %+.6f s' % OFF_CFG)
    print('    |Δ|             = %.6f s  (%.2f ms)' % (abs(off_meas - OFF_CFG),
                                                        abs(off_meas - OFF_CFG) * 1000))
    print('    配置值非零？    %s' % ('是' if abs(OFF_CFG) > 0.05 else '否 <-- 假对齐特征'))

    # ---------- 准备：每帧点云配对「该接收时刻最新的 IMU」 ----------
    imu_by_recv = sorted(imu)
    recvs = [r for r, s in imu_by_recv]
    pairs = []  # (sl, s_last)
    for rl, sl in lid:
        k = bisect.bisect_right(recvs, rl) - 1
        if k < 0:
            continue
        pairs.append((sl, imu_by_recv[k][1]))

    # ---------- [2] 逐帧配对残差 ----------
    res_cfg = [(s_imu - OFF_CFG) - sl for sl, s_imu in pairs]
    res_zero = [s_imu - sl for sl, s_imu in pairs]
    print()
    print('[2] 逐帧配对残差 = (IMU标签 - OFFSET) - 点云帧头标签')
    print('    当前配置 : 中位数 %+.6f s | 均值 %+.6f s | 标准差 %.6f s'
          % (statistics.median(res_cfg), statistics.mean(res_cfg),
             statistics.pstdev(res_cfg)))
    print('              P5 %+.6f / P95 %+.6f s'
          % (pct(res_cfg, .05), pct(res_cfg, .95)))
    print('    [对照] OFFSET=0 : 中位数 %+.6f s   <-- 两路标签仍差约 0.69 s'
          % statistics.median(res_zero))

    # ---------- [3] IMU 相对帧尾的领先量 gap ----------
    def gap_median(off):
        return statistics.median([(s_imu - off) - (sl + FRAME_LEN)
                                  for sl, s_imu in pairs])

    gap_cfg = gap_median(OFF_CFG)
    gap_zero = gap_median(0.0)
    print()
    print('[3] IMU 最新标签相对点云帧尾的领先量 gap = (IMU标签-OFFSET) - (帧头+100ms)')
    print('    gap < 0 : IMU 尚未覆盖到帧尾（需等待）；gap > 0 : IMU 已越过帧尾')
    print('    当前配置 : %+.6f s' % gap_cfg)
    print('    [对照] OFFSET=0 : %+.6f s   <-- 异常领先，正是老 fork 的假对齐状态'
          % gap_zero)
    print('    补偿把领先量拉回了 %.6f s' % (gap_zero - gap_cfg))

    # 扫描 OFFSET 找过零点
    print()
    print('    OFFSET 扫描（gap 过零点 = 两路标签最吻合的补偿量）:')
    scan = []
    i = 0.0
    while i <= 0.900001:
        scan.append((i, gap_median(i)))
        i += 0.05
    for off, g in scan:
        mark = '  <== 配置值' if abs(off - OFF_CFG) < 0.026 else ''
        print('      OFFSET=%.2f   gap=%+.4f s%s' % (off, g, mark))
    zero_cross = min(scan, key=lambda x: abs(x[1]))
    print('    数值最优 OFFSET ≈ %.2f s (gap 最接近 0)' % zero_cross[0])

    # ---------- [4] 时间戳质量 ----------
    imu_stamps = [s for r, s in imu]
    lid_stamps = [s for r, s in lid]
    inv = lambda seq: sum(1 for a, b in zip(seq, seq[1:]) if b < a)
    dt = [b - a for a, b in zip(lid_stamps, lid_stamps[1:])]
    print()
    print('[4] 时间戳质量')
    print('    IMU 标签倒退  = %d / %d' % (inv(imu_stamps), len(imu_stamps)))
    print('    点云标签倒退  = %d / %d' % (inv(lid_stamps), len(lid_stamps)))
    print('    点云帧间隔    = %.4f s (P5 %.4f / P95 %.4f)'
          % (statistics.median(dt), pct(dt, .05), pct(dt, .95)))

    # ---------- [5] 判定 ----------
    ok1 = abs(off_meas - OFF_CFG) < 0.020
    ok2 = abs(statistics.median(res_cfg)) < 0.020
    ok3 = abs(gap_cfg) < 0.050 and gap_zero > 0.30
    ok4 = inv(imu_stamps) == 0 and inv(lid_stamps) == 0
    print()
    print('[5] 静态证据判定')
    print('    %s  [1] 配置补偿量 == 独立实测值 (|Δ| < 20 ms)' % ('PASS' if ok1 else 'FAIL'))
    print('    %s  [2] 补偿后两路标签重合 (|残差中位数| < 20 ms)' % ('PASS' if ok2 else 'FAIL'))
    print('    %s  [3] IMU 领先量被拉回 0 附近，且 OFFSET=0 时确为 +0.6 s 级异常' % ('PASS' if ok3 else 'FAIL'))
    print('    %s  [4] 两路时间戳单调无倒退' % ('PASS' if ok4 else 'FAIL'))
    print()
    print('    结论: %s' % ('静态证据支持「时间基准已真正对齐」' if all([ok1, ok2, ok3, ok4])
                            else '静态证据不足，需排查'))
    print('    局限: 静态判据只能证明「两块表已对上」，不能证明动态去畸变质量。')
    print('          整机动起来看点云重影 / 轨迹闭合，才是最终判据（本文第 13 章）。')
    print('=' * 72)
    return 0 if all([ok1, ok2, ok3, ok4]) else 1


if __name__ == '__main__':
    sys.exit(main())
