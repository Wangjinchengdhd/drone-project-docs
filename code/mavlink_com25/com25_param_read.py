#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
COM25 精确回读指定参数：逐条 PARAM_REQUEST_READ + 等对应 ACK，按类型正确解码。
避免全量 PARAM_REQUEST_LIST 的串口丢包干扰。纯只读。
用法: python com25_param_read.py [参数名 ...]
"""
import struct
import sys
import time
from pymavlink import mavutil
import com25_link

PORT, BAUD = 'COM25', 115200
NAMES = sys.argv[1:] or [
    'EKF2_EV_CTRL', 'EKF2_EV_DELAY', 'EKF2_HGT_REF',
    'SYS_AUTOSTART', 'MAV_SYS_ID', 'CAL_GYRO0_XOFF',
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


def main():
    m, hb = com25_link.connect()
    if not hb:
        return 3
    armed = com25_link.armed(hb)
    print('sysid=%d compid=%d  ARMED=%s' % (m.target_system, m.target_component, armed))
    print('\n=== 逐条精确回读 ===')
    for name in NAMES:
        pid = name.encode().ljust(16, b'\x00')
        m.mav.param_request_read_send(m.target_system, m.target_component, pid, -1)
        got = None
        t0 = time.time()
        while time.time() - t0 < 3:
            msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.5)
            if msg and msg.param_id.strip('\x00') == name:
                got = decode(msg)
                break
        if got:
            print('  %-24s = %-20s [%s]' % (name, got[0], got[1]))
        else:
            print('  %-24s = [3s 内无响应]' % name)

    print('\n=== 监听 EKF_STATUS_REPORT / SYS_STATUS (4s) ===')
    t0 = time.time()
    ekf = None
    sysstat = None
    while time.time() - t0 < 4:
        msg = m.recv_match(blocking=True, timeout=0.5)
        if not msg:
            continue
        if msg.get_type() == 'EKF_STATUS_REPORT' and ekf is None:
            ekf = msg
        if msg.get_type() == 'SYS_STATUS' and sysstat is None:
            sysstat = msg
        if ekf and sysstat:
            break
    if ekf:
        print('  EKF flags=0x%04x  vel_var=%.3f posH_var=%.3f posV_var=%.3f '
              'mag_ratio=%.2f vel_ratio=%.2f posH_ratio=%.2f posV_ratio=%.2f'
              % (ekf.flags, ekf.velocity_variance, ekf.pos_horiz_variance,
                 ekf.pos_vert_variance, ekf.compass_variance,
                 ekf.vel_test_ratio, ekf.pos_test_ratio, ekf.hgt_test_ratio))
    else:
        print('  [无 EKF_STATUS_REPORT]')
    if sysstat:
        print('  SYS_STATUS  onboard_control_sensors_present=0x%08x enabled=0x%08x health=0x%08x'
              % (sysstat.onboard_control_sensors_present,
                 sysstat.onboard_control_sensors_enabled,
                 sysstat.onboard_control_sensors_health))
    m.close()
    print('\n（纯只读，未写入任何参数）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
