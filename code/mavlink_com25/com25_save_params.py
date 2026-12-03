#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
把当前参数显式写入飞控持久存储（MAV_CMD_PREFLIGHT_STORAGE / param1=WRITE）。
MAVLink PARAM_SET 只改 RAM；PX4 需要显式存储动作才能保证断电不丢。
本脚本：连接 -> 检查 ARMED -> 回读 EKF2_EV_CTRL -> 发存储命令 -> 等 COMMAND_ACK
      -> 再回读确认值仍为 0 -> 报告。不改任何参数值、不重启飞控、不解锁。
"""
import struct
import sys
import time
from pymavlink import mavutil
import com25_link

PORT, BAUD = 'COM25', 115200
TARGET = 'EKF2_EV_CTRL'
EXPECT = 0
TYPE_FMT = {1: '<B', 2: '<b', 3: '<H', 4: '<h', 5: '<I',
            6: '<i', 7: '<Q', 8: '<q', 9: '<f', 10: '<d'}


def decode(msg):
    t, v = msg.param_type, msg.param_value
    if t == 9:
        return float(v)
    fmt = TYPE_FMT.get(t)
    if not fmt:
        return v
    raw = struct.pack('<f', float(v))
    return struct.unpack(fmt, raw[:struct.calcsize(fmt)])[0]


def read_one(m, name, timeout=3):
    pid = name.encode().ljust(16, b'\x00')
    m.mav.param_request_read_send(m.target_system, m.target_component, pid, -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
        if msg and msg.param_id.strip('\x00') == name:
            return decode(msg)
    return None


def main():
    print('=== COM25 显式保存参数到飞控持久存储 ===', flush=True)
    m, hb = com25_link.connect()
    if not hb:
        print('[FAIL] 无 HEARTBEAT')
        return 3
    armed = bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
    print('[OK] sysid=%d  ARMED=%s' % (m.target_system, armed), flush=True)
    if armed:
        print('[ABORT] 飞控已解锁，拒绝执行存储动作')
        m.close()
        return 5

    print('\n--- PREFLIGHT_STORAGE 动作枚举（确认 WRITE 值）---')
    for n in dir(mavutil.mavlink):
        if 'PREFLIGHT_STORAGE_PARAMETER_ACTION' in n and not n.endswith('ENUM_END'):
            print('  %-52s = %s' % (n, getattr(mavutil.mavlink, n)))

    before = read_one(m, TARGET)
    print('\n保存前回读: %s = %s' % (TARGET, before), flush=True)

    # param1 = 1 : WRITE current parameters to persistent storage
    print('\n--- 发送 MAV_CMD_PREFLIGHT_STORAGE (245), param1=1 (WRITE) ---', flush=True)
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE, 0,
                            1, 0, 0, 0, 0, 0, 0)
    ack = None
    t0 = time.time()
    while time.time() - t0 < 6:
        msg = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=0.5)
        if msg and msg.command == mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE:
            ack = msg
            break
    if ack:
        RESULT = {0: 'ACCEPTED', 1: 'TEMPORARILY_REJECTED', 2: 'DENIED',
                  3: 'UNSUPPORTED', 4: 'FAILED', 5: 'IN_PROGRESS'}
        print('[ACK] result=%d (%s)  progress=%d' %
              (ack.result, RESULT.get(ack.result, '?'), ack.progress), flush=True)
        ok_ack = (ack.result == 0)
    else:
        print('[WARN] 6s 内无 COMMAND_ACK（飞控可能未回 ACK，仍以回读为准）', flush=True)
        ok_ack = None

    time.sleep(1)
    after = read_one(m, TARGET)
    print('\n保存后回读: %s = %s  %s' %
          (TARGET, after, '(值保持 ✓)' if after == EXPECT else '★值变化，需复核'), flush=True)
    m.close()
    print('\n=== %s：参数已发送写盘命令；%s；未重启飞控、未解锁 ==='
          % ('[OK]' if after == EXPECT else '[WARN]',
             'ACK 接受' if ok_ack else 'ACK 未确认/被拒（建议下次上电回读复核）'))
    return 0 if (after == EXPECT and ok_ack is not False) else 7


if __name__ == '__main__':
    sys.exit(main())
