#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
COM25 / MAVLink：把 EKF2_EV_CTRL 写为 0（关闭视觉位姿融合），回到装机标定前的干净基线。

背景：台架未标定（EV_POS_* 全 0、外参/轴系为 UNCALIBRATED DESK BENCH 假设），
但 EKF2_EV_CTRL=7 一直开着，未标定位姿持续喂入 EKF。Disarmed 时无害，
装机后若遗忘则是实打实的风险。等装机完成外参/杆臂/EV_DELAY 标定后再开。

安全约束：
- 写入前检查 ARMED，解锁则拒绝
- 按 MAV_PARAM_TYPE 正确编码 INT32（把 int32 位模式塞进 MAVLink 的 float 字段）
- 写入后逐条精确回读，确认只有目标参数变化、其它参数未动
- 不重启飞控、不解锁、不改其它参数
"""
import struct
import sys
import time
from pymavlink import mavutil
import com25_link

PORT, BAUD = 'COM25', 115200
TARGET = 'EKF2_EV_CTRL'
NEW_INT = 0
CHECK = [
    'EKF2_EV_CTRL', 'EKF2_EV_DELAY',
    'EKF2_EV_POS_X', 'EKF2_EV_POS_Y', 'EKF2_EV_POS_Z',
    'EKF2_HGT_REF', 'SYS_AUTOSTART', 'MAV_SYS_ID',
]
TYPE_FMT = {1: '<B', 2: '<b', 3: '<H', 4: '<h', 5: '<I',
            6: '<i', 7: '<Q', 8: '<q', 9: '<f', 10: '<d'}
TYPE_NAME = {1: 'UINT8', 2: 'INT8', 3: 'UINT16', 4: 'INT16', 5: 'UINT32',
             6: 'INT32', 7: 'UINT64', 8: 'INT64', 9: 'REAL32', 10: 'REAL64'}


def decode(msg):
    t, v = msg.param_type, msg.param_value
    if t == 9:
        return float(v), 'REAL32'
    fmt = TYPE_FMT.get(t)
    if not fmt:
        return v, 'TYPE%d' % t
    raw = struct.pack('<f', float(v))
    return struct.unpack(fmt, raw[:struct.calcsize(fmt)])[0], TYPE_NAME[t]


def read_one(m, name, timeout=3):
    pid = name.encode().ljust(16, b'\x00')
    m.mav.param_request_read_send(m.target_system, m.target_component, pid, -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
        if msg and msg.param_id.strip('\x00') == name:
            return decode(msg), msg.param_type
    return None, None


def main():
    print('=== COM25 关闭视觉位姿融合：EKF2_EV_CTRL -> 0 ===', flush=True)
    m, hb = com25_link.connect()
    if not hb:
        print('[FAIL] 无 HEARTBEAT，通道不可用')
        return 3
    armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    print('[OK] sysid=%d compid=%d  ARMED=%s' % (m.target_system, m.target_component, armed), flush=True)
    if armed:
        print('[ABORT] 飞控已解锁，拒绝写参数')
        m.close()
        return 5

    print('\n--- 写入前基线（逐条精确回读）---')
    before = {}
    for k in CHECK:
        got, pt = read_one(m, k)
        before[k] = got
        print('  %-20s = %-12s [%s]' % (k, got[0], got[1]) if got
              else '  %-20s = [3s 无响应]' % k)
    if before.get(TARGET) is None:
        print('[FAIL] 读不到目标参数，放弃写入')
        m.close()
        return 4
    old_val = before[TARGET][0]
    _, cur_pt = read_one(m, TARGET)
    print('  目标 %s = %s  param_type=%d (6=INT32)' % (TARGET, old_val, cur_pt))

    if old_val == NEW_INT:
        print('\n[SKIP] 已经是 0，无需写入')
    else:
        if cur_pt != 6:
            print('[FAIL] 目标参数不是 INT32 (type=%d)，拒绝猜测编码' % cur_pt)
            m.close()
            return 6
        raw = struct.unpack('<f', struct.pack('<i', NEW_INT))[0]
        pid = TARGET.encode().ljust(16, b'\x00')
        print('\n--- PARAM_SET  %s = %d  (INT32, float 位模式 %.6g) ---'
              % (TARGET, NEW_INT, raw), flush=True)
        m.mav.param_set_send(m.target_system, m.target_component, pid, raw, 6)
        ack = None
        t0 = time.time()
        while time.time() - t0 < 8:
            msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
            if msg and msg.param_id.strip('\x00') == TARGET:
                ack = decode(msg)
                break
        if ack:
            print('[ACK] %s = %s [%s]' % (TARGET, ack[0], ack[1]), flush=True)
        else:
            print('[WARN] 8s 内无 ACK，改为主动回读确认', flush=True)

    time.sleep(0.5)
    print('\n--- 写入后逐条精确回读（确认无意外改动）---')
    ok = True
    for k in CHECK:
        got, _ = read_one(m, k)
        b = before.get(k)
        mark = ''
        if got and b and got[0] != b[0]:
            mark = '  <== 已变更'
            if k != TARGET:
                ok = False
                mark += '  ★意外改动!'
        print('  %-20s = %-12s [%s]%s' % (k, got[0], got[1], mark) if got
              else '  %-20s = [3s 无响应]' % k)
        if k == TARGET and (not got or got[0] != NEW_INT):
            ok = False
    m.close()
    print('\n=== %s：%s  %s -> %s；其它参数 %s；未重启飞控、未解锁 ==='
          % ('[OK] 完成' if ok else '[FAIL] 需人工复核',
             TARGET, old_val, NEW_INT,
             '未改动 ✓' if ok else '★有意外改动'))
    return 0 if ok else 7


if __name__ == '__main__':
    sys.exit(main())
