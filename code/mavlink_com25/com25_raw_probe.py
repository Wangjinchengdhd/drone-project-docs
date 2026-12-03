#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""COM25 无 MAVLink 心跳的端口级诊断（纯只读，不写任何飞控参数）。

对每个候选波特率：
  1) 独占打开串口，设置 DTR/RTS，被动读 1.5 s 原始字节；
  2) 主动发送 GCS HEARTBEAT + PARAM_REQUEST_LIST + REQUEST_MESSAGE(AUTOPILOT_VERSION)；
  3) 再读 2.5 s，检测 MAVLink 帧头(0xFE/0xFD)并打印前若干字节。
"""
import sys
import time
import serial
from pymavlink import mavutil

mavlink = mavutil.mavlink

PORT = sys.argv[1] if len(sys.argv) > 1 else 'COM25'
BAUDS = [115200, 921600, 57600, 230400, 460800, 9600]


def send_requests(s):
    m = mavlink.MAVLink(None)
    frames = b''
    frames += m.heartbeat_encode(
        mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0).pack(m)
    frames += m.param_request_list_encode(1, 1).pack(m)
    frames += m.command_long_encode(
        1, 1, mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
        mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0).pack(m)
    s.write(frames)
    return len(frames)


def probe(baud):
    tag = '%s @ %d' % (PORT, baud)
    try:
        s = serial.Serial(PORT, baud, timeout=0.2, write_timeout=1)
    except Exception as e:
        print('  %-18s 打开失败: %s' % (tag, e))
        return False
    try:
        try:
            s.setDTR(True)
            s.setRTS(False)
        except Exception:
            pass
        time.sleep(0.3)
        s.reset_input_buffer()

        buf = b''
        t0 = time.time()
        while time.time() - t0 < 1.5:
            d = s.read(512)
            if d:
                buf += d
        passive = len(buf)

        n = send_requests(s)
        t0 = time.time()
        while time.time() - t0 < 2.5:
            d = s.read(512)
            if d:
                buf += d

        magic = sum(1 for b in buf if b in (0xFE, 0xFD))
        printable = ''.join(chr(b) if 32 <= b < 127 else '.' for b in buf[:60])
        print('  %-18s 被动=%4dB 主动发=%3dB 合计=%5dB  MAVLink帧头候选=%d' %
              (tag, passive, n, len(buf), magic))
        if buf:
            print('      前 60 字节: %s' % printable)
            print('      hex      : %s' % buf[:24].hex())
        return len(buf) > 0
    finally:
        s.close()


print('端口诊断: %s（纯只读，不写飞控参数）' % PORT)
any_data = False
for b in BAUDS:
    if probe(b):
        any_data = True
print()
print('结论: %s' % ('至少一个波特率收到字节，请据此确定可用配置'
                    if any_data else '所有波特率下端口均无任何字节 —— 飞控 USB CDC 未输出数据'))
