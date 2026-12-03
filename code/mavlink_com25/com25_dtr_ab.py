#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A/B 对照：确认 COM25 无 HEARTBEAT 是否由 DTR 未置位导致。"""
import time
from pymavlink import mavutil

PORT = 'COM25'
BAUD = 115200


def trial(name, set_dtr):
    print('--- %s ---' % name, flush=True)
    try:
        m = mavutil.mavlink_connection(PORT, baud=BAUD)
    except Exception as e:
        print('  打开失败: %r' % (e,))
        return
    try:
        if set_dtr and hasattr(m, 'port'):
            try:
                m.port.setDTR(True)
                m.port.setRTS(False)
                print('  已置 DTR=True / RTS=False')
            except Exception as e:
                print('  设置 DTR 失败: %r' % (e,))
        hb = m.wait_heartbeat(timeout=6)
        if hb:
            print('  [OK] HEARTBEAT  sysid=%d compid=%d type=%d autopilot=%d' %
                  (hb.get_srcSystem(), hb.get_srcComponent(), hb.type, hb.autopilot))
        else:
            print('  [FAIL] 6s 内无 HEARTBEAT')
    finally:
        m.close()
        time.sleep(0.5)


trial('A: 原脚本方式（不显式设 DTR）', False)
trial('B: 显式置位 DTR', True)
