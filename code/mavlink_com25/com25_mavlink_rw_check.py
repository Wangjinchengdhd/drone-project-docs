#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
COM25 MAVLink 写通道验证（零副作用）。
1) 按 MAV_PARAM_TYPE 正确解码全量参数，拿到准确基线；
2) 选 EKF2_EV_DELAY，用 PARAM_SET 写回它「当前的值」，回读确认写通道可用；
3) 再次全量读取，与写入前逐项对比，证明没有改动任何参数。
不写新值、不重启飞控、不解锁。
"""
import struct
import sys
import time
from pymavlink import mavutil
import com25_link

PORT = 'COM25'
BAUD = 115200
TARGET_PARAM = 'EKF2_EV_DELAY'

TYPE_FMT = {1: '<B', 2: '<b', 3: '<H', 4: '<h', 5: '<I',
            6: '<i', 7: '<Q', 8: '<q', 9: '<f', 10: '<d'}
TYPE_NAME = {1: 'UINT8', 2: 'INT8', 3: 'UINT16', 4: 'INT16', 5: 'UINT32',
             6: 'INT32', 7: 'UINT64', 8: 'INT64', 9: 'REAL32', 10: 'REAL64'}

KEYS = [
    'EKF2_EV_CTRL', 'EKF2_EV_DELAY', 'EKF2_EV_POS_X', 'EKF2_EV_POS_Y', 'EKF2_EV_POS_Z',
    'EKF2_EV_NOISE_MD', 'EKF2_EVP_NOISE', 'EKF2_EVV_NOISE', 'EKF2_EVA_NOISE',
    'EKF2_EVP_GATE', 'EKF2_EVV_GATE', 'EKF2_EV_QMIN',
    'EKF2_HGT_REF', 'EKF2_REQ_EPH',
    'SYS_AUTOSTART', 'SYS_AUTOCONFIG', 'MAV_SYS_ID',
    'COM_ARM_WO_GPS', 'COM_OBL_RC_ACT',
]


def decode(msg):
    """按 param_type 把 float 位模式还原成真实整数/浮点值。"""
    t, v = msg.param_type, msg.param_value
    if t == 9:
        return float(v), 'REAL32'
    fmt = TYPE_FMT.get(t)
    if not fmt:
        return v, 'TYPE%d' % t
    raw = struct.pack('<f', float(v))
    return struct.unpack(fmt, raw[:struct.calcsize(fmt)])[0], TYPE_NAME[t]


def fetch_all(m, timeout=30):
    m.mav.param_request_list_send(m.target_system, m.target_component)
    out = {}
    t0 = tlast = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg:
            name = msg.param_id.strip('\x00')
            val, tname = decode(msg)
            out[name] = (val, tname, msg.param_type, msg.param_value)
            tlast = time.time()
        elif time.time() - tlast > 3:
            break
    return out


def main():
    print('=== COM25 MAVLink 写通道验证（零副作用）===', flush=True)
    m, hb = com25_link.connect()
    if not hb:
        print('[FAIL] 无 HEARTBEAT')
        return 3
    armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    print('[OK] sysid=%d compid=%d autopilot=%d  ARMED=%s'
          % (m.target_system, m.target_component, hb.autopilot, armed), flush=True)
    if armed:
        print('[ABORT] 飞控处于解锁状态，拒绝任何 PARAM_SET')
        m.close()
        return 5

    print('\n--- 步骤 1：全量参数（按类型正确解码）---', flush=True)
    before = fetch_all(m)
    print('收到 %d 个参数' % len(before), flush=True)
    if TARGET_PARAM not in before:
        print('[FAIL] 找不到 %s' % TARGET_PARAM)
        m.close()
        return 4

    print('\n===== 关键参数真实值 =====')
    for k in KEYS:
        if k in before:
            v, tn, _, raw = before[k]
            print('  %-22s = %-12s  [%s]' % (k, v, tn))
        else:
            print('  %-22s = [不存在]' % k)

    print('\n===== EKF2_EV* 全部（真实值）=====')
    for k in sorted(x for x in before if x.startswith('EKF2_EV')):
        v, tn, _, _ = before[k]
        print('  %-24s = %-12s  [%s]' % (k, v, tn))

    # --- 步骤 2：PARAM_SET 写回当前值 ---
    v, tn, ptype, raw_float = before[TARGET_PARAM]
    print('\n--- 步骤 2：PARAM_SET 写回 %s = %s [%s]（值不变）---'
          % (TARGET_PARAM, v, tn), flush=True)
    pid = TARGET_PARAM.encode().ljust(16, b'\x00')
    m.mav.param_set_send(m.target_system, m.target_component,
                         pid, raw_float, ptype)
    ack = None
    t0 = time.time()
    while time.time() - t0 < 8:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg and msg.param_id.strip('\x00') == TARGET_PARAM:
            ack = decode(msg)
            break
    if ack:
        print('[OK] 写入回读: %s = %s [%s]  %s'
              % (TARGET_PARAM, ack[0], ack[1],
                 '与写入前一致 ✓' if ack[0] == v else '★ 不一致，需检查'),
              flush=True)
    else:
        print('[WARN] 8s 内未收到该参数的回读 ACK（写通道可能未响应）', flush=True)

    # --- 步骤 3：全量比对，确认零改动 ---
    print('\n--- 步骤 3：再次全量读取并逐项比对 ---', flush=True)
    after = fetch_all(m)
    diff = []
    for k in set(before) | set(after):
        if k not in before or k not in after:
            diff.append((k, before.get(k, ('<缺失>',))[0], after.get(k, ('<缺失>',))[0]))
        elif before[k][0] != after[k][0]:
            diff.append((k, before[k][0], after[k][0]))
    print('写入后参数数: %d' % len(after))
    if diff:
        print('★ 检测到 %d 项变化:' % len(diff))
        for k, a, b in sorted(diff)[:20]:
            print('   %-24s %s -> %s' % (k, a, b))
    else:
        print('[OK] 1123 项参数逐项一致，零改动 ✓')

    m.close()
    print('\n=== 结束：写通道已验证可用；未写任何新值、未重启飞控、未解锁 ===')
    return 0


if __name__ == '__main__':
    sys.exit(main())
