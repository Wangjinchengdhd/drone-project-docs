#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
动态验证离线分析（rosbag2 sqlite3 分片，标准反序列化）。
输出：
  A 各话题完整性 / 频率 / 时间戳单调性
  B 端到端延迟：雷达采样 -> bridge 发布 -> bag 接收（EKF2_EV_DELAY 的依据）
  C IMU <-> EV 时间对齐：运动起始检测 + 角速度/偏航率互相关
  D 轨迹闭合：往返后回到原位的误差、运动幅度
  E 静止段位姿稳定性
  F 去畸变参考指标：/cloud_registered 逐帧 PCA 平面厚度，静止段 vs 运动段
用法: python3 analyze_dynamic.py /tmp/dyn_verify_bag
"""
import glob
import math
import os
import sqlite3
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry, SensorCombined

TOPIC_TYPE = {
    '/livox/imu': Imu,
    '/Odometry': Odometry,
    '/fmu/in/vehicle_visual_odometry': VehicleOdometry,
    '/fmu/out/sensor_combined': SensorCombined,
    '/cloud_registered': PointCloud2,
}
EV = '/fmu/in/vehicle_visual_odometry'
FCIMU = '/fmu/out/sensor_combined'
LIMU = '/livox/imu'
ODOM = '/Odometry'
CLOUD = '/cloud_registered'


def stamp_ns(m, name):
    if name == EV:
        return int(m.timestamp_sample) * 1000
    if name == FCIMU:
        # PX4 1.15 的 SensorCombined 无 timestamp_sample 字段，退用 timestamp
        ts = getattr(m, 'timestamp_sample', 0)
        if not ts:
            ts = m.timestamp
        return int(ts) * 1000
    return int(m.header.stamp.sec) * 1_000_000_000 + int(m.header.stamp.nanosec)


def load(bag):
    out = {k: [] for k in TOPIC_TYPE}
    files = sorted(glob.glob(os.path.join(bag, '*.db3')))
    print('分片数: %d' % len(files))
    for db in files:
        con = sqlite3.connect(db)
        tm = dict(con.execute('select id, name from topics'))
        for tid, recv, data in con.execute('select topic_id, timestamp, data from messages'):
            name = tm.get(tid)
            cls = TOPIC_TYPE.get(name)
            if cls is None:
                continue
            try:
                out[name].append((int(recv), deserialize_message(bytes(data), cls)))
            except Exception:
                pass
        con.close()
    for k in out:
        out[k].sort(key=lambda x: x[0])
    return out


def pct(a, p):
    return float(np.percentile(np.asarray(a, dtype=float), p)) if len(a) else float('nan')


def section(t):
    print('\n' + '=' * 68 + '\n' + t + '\n' + '=' * 68)


def main():
    bag = sys.argv[1] if len(sys.argv) > 1 else '/tmp/dyn_verify_bag'
    d = load(bag)

    # ---------- A 完整性 ----------
    section('A. 数据完整性')
    T0, T1 = None, None
    for name in TOPIC_TYPE:
        recs = d[name]
        if not recs:
            print('  %-38s 无数据' % name)
            continue
        ts = np.array([stamp_ns(m, name) for _, m in recs], dtype=float)
        recv = np.array([r for r, _ in recs], dtype=float)
        back = int(np.sum(np.diff(ts) < 0))
        dur = (ts[-1] - ts[0]) / 1e9
        hz = (len(ts) - 1) / dur if dur > 0 else 0
        print('  %-38s n=%6d  %7.2f Hz  标签倒退 %d  span %.1fs'
              % (name, len(ts), hz, back, dur))
        if T0 is None or ts[0] < T0:
            T0 = ts[0]
        if T1 is None or ts[-1] > T1:
            T1 = ts[-1]
    if T0 is None:
        print('无有效数据，退出')
        return 1
    print('  全局时间窗: %.3f ~ %.3f s (相对起点)'
          % (0.0, (T1 - T0) / 1e9))

    # ---------- B 端到端延迟 ----------
    section('B. 端到端延迟（EKF2_EV_DELAY 依据）')
    ev = d[EV]
    if ev:
        sample_to_pub = [(int(m.timestamp) * 1000 - stamp_ns(m, EV)) / 1e6 for _, m in ev]
        sample_to_recv = [(r - stamp_ns(m, EV)) / 1e6 for r, m in ev]
        pub_to_recv = [(r - int(m.timestamp) * 1000) / 1e6 for r, m in ev]
        for label, a in (('采样->bridge发布 (FAST-LIO+门限)', sample_to_pub),
                         ('采样->bag接收   (总管线滞后)', sample_to_recv),
                         ('发布->bag接收   (DDS传输)', pub_to_recv)):
            print('  %-36s 中位 %7.1f ms  p95 %7.1f ms  最大 %7.1f ms'
                  % (label, pct(a, 50), pct(a, 95), max(a)))
        print('  → 注意：以上是「数据到达滞后」，由 EKF2 的历史状态缓冲吸收；')
        print('    EKF2_EV_DELAY 修正的是「EV 时间戳本身的偏差」，二者不是同一量。')
        print('    bridge 的 timestamp_sample 取自 /Odometry 雷达采样时刻，正是官方推荐做法，')
        print('    故 EV_DELAY=0 即为合理值；终值须用飞行日志 innovation / IMU-EV 速率偏移标定。')
    else:
        print('  无 EV 数据')

    # ---------- C IMU / EV 时间对齐 ----------
    section('C. IMU <-> EV 时间戳对齐')
    # 时间序列（秒，相对全局起点）
    def series_imu(name, getter):
        if not d[name]:
            return None, None
        t = np.array([(stamp_ns(m, name) - T0) / 1e9 for _, m in d[name]])
        v = np.array([getter(m) for _, m in d[name]])
        ok = np.isfinite(v) & np.isfinite(t)
        return t[ok], v[ok]

    t_fc, gyr_fc = series_imu(FCIMU, lambda m: float(m.gyro_rad[2]))
    t_li, gyr_li = series_imu(LIMU, lambda m: float(m.angular_velocity.z))

    # EV: 位置 + 偏航角（由 q 解算）
    t_ev, pos_ev, yaw_ev = None, None, None
    if ev:
        tt, pp, yy = [], [], []
        for _, m in ev:
            w, x, y, z = [float(q) for q in m.q]
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            tt.append((stamp_ns(m, EV) - T0) / 1e9)
            pp.append([float(c) for c in m.position])
            yy.append(yaw)
        t_ev = np.array(tt)
        pos_ev = np.array(pp)
        yaw_ev = np.unwrap(np.array(yy))

    # 先报告位姿到底变了没有，避免空录被当成"对齐良好"
    if pos_ev is not None:
        print('  EV 位置峰峰 x/y/z = %.4f / %.4f / %.4f m'
              % tuple(np.ptp(pos_ev, axis=0)))

    # 综合运动能量：3 轴陀螺模长 + 去重力加速度偏差（兼容纯平移与纯旋转）
    def energy_series():
        use_li = len(d[LIMU]) > 50
        name = LIMU if use_li else FCIMU
        recs = d[name]
        if not recs:
            return None, None, ''
        tt, gg, aa = [], [], []
        for _, mm in recs:
            tt.append((stamp_ns(mm, name) - T0) / 1e9)
            if use_li:
                gg.append([mm.angular_velocity.x, mm.angular_velocity.y, mm.angular_velocity.z])
                aa.append([mm.linear_acceleration.x, mm.linear_acceleration.y, mm.linear_acceleration.z])
            else:
                gg.append(list(mm.gyro_rad))
                aa.append(list(mm.accelerometer_m_s2))
        tt = np.array(tt); gg = np.array(gg); aa = np.array(aa)
        grid = np.arange(tt[0], tt[-1], 0.05)
        e = (np.interp(grid, tt, np.linalg.norm(gg, axis=1))
             + 0.4 * np.interp(grid, tt, np.abs(np.linalg.norm(aa, axis=1) - 9.81)))
        k = max(1, int(0.4 / 0.05))
        e = np.convolve(e, np.ones(k) / k, mode='same')
        return grid, e, ('雷达IMU' if use_li else '飞控IMU')

    moving = None
    grid, energy, ename = energy_series()
    if grid is not None and len(grid) > 50:
        base = energy[grid < 10]          # 前 10 s 作为静止基线
        thr = max(0.05, float(base.mean() + 5 * base.std()))
        act = energy > thr
        kk = max(1, int(0.5 / 0.05))
        frac = np.convolve(act.astype(float), np.ones(kk) / kk, mode='same')
        active = frac > 0.4
        if active.any():
            i0 = int(np.argmax(active))
            i1 = int(len(active) - 1 - np.argmax(active[::-1]))
            moving = (float(grid[i0]), float(grid[i1]))
            print('  检测到运动区间(%s综合能量): %.2f ~ %.2f s (%.1fs, 阈值 %.3f)'
                  % (ename, moving[0], moving[1], moving[1] - moving[0], thr))
    # EV 位移兜底：IMU 没检出但位姿明显变了
    if moving is None and t_ev is not None and pos_ev is not None and len(pos_ev) > 20:
        p_ref = np.median(pos_ev[:20], axis=0)
        disp = np.linalg.norm(pos_ev - p_ref, axis=1)
        act = disp > 0.03
        if act.sum() > 5:
            moving = (float(t_ev[act][0]), float(t_ev[act][-1]))
            print('  由 EV 位移检出运动区间: %.2f ~ %.2f s' % moving)
    if moving is None:
        print('  [WARN] 未检测到明显运动 —— 本次数据不足以做动态判定，需重录')

    # 运动起始：IMU 能量首次超阈 vs EV 位置首次偏离起点
    if moving and t_ev is not None and pos_ev is not None:
        p0 = np.median(pos_ev[t_ev < moving[0] - 1.0], axis=0) if np.any(t_ev < moving[0] - 1.0) else pos_ev[0]
        disp = np.linalg.norm(pos_ev - p0, axis=1)
        dth = 0.01
        i_ev = next((i for i in range(len(t_ev)) if disp[i] > dth and t_ev[i] > moving[0] - 2), None)
        if i_ev is not None:
            print('  运动起始: IMU %.3f s  /  EV位置偏离10mm %.3f s  →  差 %+.0f ms'
                  % (moving[0], t_ev[i_ev], (t_ev[i_ev] - moving[0]) * 1000))
            print('  (EV 时间戳取自雷达采样时刻，此差应接近 0；明显为正表示标记偏晚)')

    # 互相关：IMU gyro_z vs EV 偏航率（优先飞控 IMU，飞控未随动则改用雷达 IMU）
    ref_t, ref_g, ref_name = t_fc, gyr_fc, '飞控IMU'
    if ref_t is None or len(ref_t) < 30 or float(np.std(ref_g)) < 0.02:
        ref_t, ref_g, ref_name = t_li, gyr_li, '雷达IMU'
    if ref_t is not None and t_ev is not None and len(t_ev) > 20:
        dt = np.diff(t_ev)
        yr = np.zeros_like(yaw_ev)
        yr[1:] = np.diff(yaw_ev) / np.maximum(dt, 1e-6)
        valid = np.zeros_like(yaw_ev, dtype=bool)
        valid[1:] = (dt > 0) & np.isfinite(yr[1:])
        t_yr, yr = t_ev[valid], yr[valid]
        # 限制在运动区间附近以增强信噪
        lo = moving[0] - 2 if moving else ref_t[0]
        hi = moving[1] + 2 if moving else ref_t[-1]
        m1 = (ref_t >= lo) & (ref_t <= hi)
        m2 = (t_yr >= lo) & (t_yr <= hi)
        if m1.sum() > 30 and m2.sum() > 5 and np.std(ref_g[m1]) > 1e-4:
            a_t, a_v = ref_t[m1], ref_g[m1]
            grid = np.arange(max(a_t[0], t_yr[m2][0]) + 0.1,
                             min(a_t[-1], t_yr[m2][-1]) - 0.1, 0.01)
            a = np.interp(grid, a_t, a_v)
            a = (a - a.mean()) / (a.std() + 1e-9)
            best = (-2.0, 0.0)
            for L in np.arange(-0.30, 0.301, 0.01):
                b = np.interp(grid, t_yr[m2] + L, yr[m2])
                if np.std(b) < 1e-6:
                    continue
                c = float(np.corrcoef(a, b)[0, 1])
                if c > best[0]:
                    best = (c, L)
            print('  互相关(%s gyro_z vs EV偏航率): 峰值 r=%.2f @ 曲线右移 %+.0f ms'
                  % (ref_name, best[0], best[1] * 1000))
            print('  → EV 标记偏移 δ ≈ %+.0f ms (δ>0 表示时间戳偏晚)；|δ| 小说明时间标记正确'
                  % (-best[1] * 1000))
        else:
            print('  互相关: 运动段信噪不足，跳过')
    else:
        print('  互相关: 数据不足，跳过')

    # ---------- D 轨迹闭合 ----------
    section('D. 轨迹闭合（往返回原位）')
    if t_ev is not None and pos_ev is not None and moving:
        pre = t_ev < min(moving[0] - 1.0, 8.0)
        post = t_ev > max(moving[1] + 1.0, (T1 - T0) / 1e9 - 8.0)
        if pre.sum() >= 5 and post.sum() >= 5:
            p0 = np.median(pos_ev[pre], axis=0)
            p1 = np.median(pos_ev[post], axis=0)
            err = float(np.linalg.norm(p1 - p0))
            maxd = float(np.max(np.linalg.norm(pos_ev - p0, axis=1)))
            path = float(np.sum(np.linalg.norm(np.diff(pos_ev, axis=0), axis=1)))
            print('  起始静止位姿  [%.4f, %.4f, %.4f] m (n=%d)' % (*p0, pre.sum()))
            print('  末尾静止位姿  [%.4f, %.4f, %.4f] m (n=%d)' % (*p1, post.sum()))
            print('  ★ 闭合误差 = %.4f m (%.1f mm)' % (err, err * 1000))
            print('  最大离起点位移 %.3f m   累计路径长度 %.3f m' % (maxd, path))
            y0 = float(np.median(yaw_ev[pre]))
            y1 = float(np.median(yaw_ev[post]))
            dy = (y1 - y0 + math.pi) % (2 * math.pi) - math.pi
            print('  偏航回正误差 = %+.2f deg' % math.degrees(dy))
        else:
            print('  静止段样本不足（需动作前后各留 >1s 静止）')
    else:
        print('  数据不足')

    # ---------- E 静止稳定性 ----------
    section('E. 位姿稳定性（静止段）')
    if t_ev is not None and pos_ev is not None and moving:
        for label, mask in (('起始', t_ev < min(moving[0] - 1.0, 8.0)),
                            ('末尾', t_ev > max(moving[1] + 1.0, (T1 - T0) / 1e9 - 8.0))):
            if mask.sum() >= 5:
                s = np.std(pos_ev[mask], axis=0)
                print('  %s静止段 位置标准差 xyz = %.2f / %.2f / %.2f mm'
                      % (label, *(s * 1000)))

    # ---------- F 去畸变平面厚度 ----------
    section('F. 去畸变参考指标（/cloud_registered PCA 平面厚度）')
    if d[CLOUD] and moving:
        vals = []
        for r, m in d[CLOUD]:
            t = (stamp_ns(m, CLOUD) - T0) / 1e9
            try:
                offs = {f.name: f.offset for f in m.fields if f.name in ('x', 'y', 'z')}
                if len(offs) < 3:
                    continue
                ps = m.point_step
                n = min(m.width * m.height, 20000)
                if n < 200 or ps <= 0 or len(m.data) < n * ps:
                    continue
                dtype = np.dtype({'names': ['x', 'y', 'z'],
                                  'formats': ['<f4'] * 3,
                                  'offsets': [offs['x'], offs['y'], offs['z']],
                                  'itemsize': ps})
                arr = np.frombuffer(bytes(m.data), dtype=dtype, count=n)
                p = np.column_stack([arr['x'], arr['y'], arr['z']]).astype(float)
                p = p[np.isfinite(p).all(axis=1)]
                if len(p) < 200:
                    continue
                p = p - p.mean(0)
                e = np.linalg.eigvalsh(p.T @ p / len(p))
                vals.append((t, math.sqrt(max(e[0], 0.0))))
            except Exception:
                continue
        if len(vals) >= 10:
            v = np.array(vals)
            st = v[(v[:, 0] < moving[0] - 1) | (v[:, 0] > moving[1] + 1)][:, 1]
            mo = v[(v[:, 0] >= moving[0]) & (v[:, 0] <= moving[1])][:, 1]
            print('  解析 %d 帧；静止 %d 帧 / 运动 %d 帧' % (len(v), len(st), len(mo)))
            if len(st) and len(mo):
                a, b = float(np.median(st)), float(np.median(mo))
                print('  平面厚度中位: 静止 %.4f m  /  运动 %.4f m  →  比值 %.2f'
                      % (a, b, b / a if a > 0 else float('nan')))
                print('  (比值≈1 表示运动未引入明显模糊/重影；显著>1 需结合 RViz 目视复核)')
        else:
            print('  有效帧不足，跳过')
    else:
        print('  无 /cloud_registered 或运动区间，跳过')

    section('结论提示')
    print('  · 静态指标（闭合误差、静止稳定性）只反映里程计一致性，不能单独证明时间对齐；')
    print('  · 最终验收仍需 RViz 目视 /cloud_registered 重影 + 有 GPS/动捕参考的轨迹对比；')
    print('  · EKF2_EV_DELAY 写入前请先确认飞控 Disarmed，参数生效可能需重启飞控。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
