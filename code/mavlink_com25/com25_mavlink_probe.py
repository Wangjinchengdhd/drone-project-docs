#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
COM25 MAVLink 只读探测。
用途：在通过 Windows USB(COM25) 向 PX4 写参数之前，确认链路可用并采集参数基线。
严格只读：只发 REQUEST 类命令与参数读取请求，绝不发送 PARAM_SET / COMMAND_DO_ARM / 重启。
"""
import sys
import time
from pymavlink import mavutil
import com25_link

PORT = 'COM25'
BAUD = 115200

# 关心的参数（存在则打印；不存在的也列出，便于判断固件版本）
KEYS = [
    'EKF2_EV_CTRL', 'EKF2_EV_DELAY',
    'EKF2_EV_POS_X', 'EKF2_EV_POS_Y', 'EKF2_EV_POS_Z',
    'EKF2_EV_NOISE_MD', 'EKF2_EVP_NOISE', 'EKF2_EVV_NOISE',
    'EKF2_EVA_NOISE', 'EKF2_EV_TAU', 'EKF2_EV_QMIN',
    'EKF2_AID_MASK', 'EKF2_HGT_REF', 'EKF2_POS_DELAY', 'EKF2_REQ_EPH',
    'SYS_AUTOSTART', 'SYS_AUTOCONFIG', 'MAV_SYS_ID',
    'COM_ARM_WO_GPS', 'COM_OBL_ACT', 'COM_OBL_RC_ACT',
]


def main():
    print('连接 %s @ %d (只读探测，含 CDC 唤醒)' % (PORT, BAUD), flush=True)
    m, hb = com25_link.connect(PORT, BAUD, timeout=12)
    if not hb:
        return 3

    armed = com25_link.armed(hb)
    print('[OK] HEARTBEAT  sysid=%d compid=%d  type=%d autopilot=%d '
          'base_mode=0x%02x custom_mode=0x%02x'
          % (m.target_system, m.target_component, hb.type, hb.autopilot,
             hb.base_mode, hb.custom_mode), flush=True)
    print('     ARMED = %s   %s' % (armed, '<<< 危险：飞控已解锁!' if armed else '(未解锁，安全)'),
          flush=True)

    # 固件版本
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
        mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
        0, 0, 0, 0, 0, 0)
    av = m.recv_match(type='AUTOPILOT_VERSION', blocking=True, timeout=5)
    if av:
        v = av.flight_sw_version
        print('[OK] AUTOPILOT_VERSION  fw=%d.%d.%d (type=%d)  board=%d  '
              'custom=%s'
              % ((v >> 24) & 0xff, (v >> 16) & 0xff, (v >> 8) & 0xff, v & 0xff,
                 av.board_version,
                 ''.join(chr(c) for c in av.flight_custom_version if c)),
              flush=True)
    else:
        print('[--] 未收到 AUTOPILOT_VERSION（不影响参数读取）', flush=True)

    # 全量参数（只读）
    print('\n请求全量参数列表 PARAM_REQUEST_LIST ...', flush=True)
    m.mav.param_request_list_send(m.target_system, m.target_component)
    params = {}
    t_start = time.time()
    t_last = time.time()
    while time.time() - t_start < 30:
        msg = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg:
            params[msg.param_id.strip('\x00')] = msg.param_value
            t_last = time.time()
        elif time.time() - t_last > 3:
            break
    print('[OK] 收到 %d 个参数，耗时 %.1fs' % (len(params), time.time() - t_start),
          flush=True)

    if not params:
        print('[FAIL] 未读到任何参数，链路可能不完整')
        m.close()
        return 4

    print('\n===== 关键参数当前值 =====')
    for k in KEYS:
        if k in params:
            print('  %-24s = %s' % (k, params[k]))
        else:
            print('  %-24s = [不存在]' % k)

    print('\n===== 所有 EKF2_EV* 参数 =====')
    ev = {k: v for k, v in params.items() if k.startswith('EKF2_EV')}
    if ev:
        for k in sorted(ev):
            print('  %-28s = %s' % (k, ev[k]))
    else:
        print('  [无] —— 该固件可能用 EKF2_AID_MASK 旧式配置')

    print('\n===== MAVLink 链路统计 =====')
    print('  target_system=%d  target_component=%d' % (m.target_system, m.target_component))

    m.close()
    print('\n探测结束（未写入任何参数、未重启飞控、未解锁）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
