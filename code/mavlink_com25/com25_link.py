#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""COM25 / PX4 USB CDC 的可靠连接助手（所有 COM25 脚本共用）。

背景（2026-11-23 排查）：
  PX4 FMU v6C.x 的 USB 是 CDC-ACM 虚拟串口（VID_3185&PID_0038），
  波特率参数被忽略。首次打开串口时飞控**不会主动推流**，
  因此「打开连接 -> wait_heartbeat() 纯被动等待」会超时报「无 HEARTBEAT」，
  尽管端口实际有数据。实测：首次被动读 0 字节，主动发一帧 MAVLink 请求后
  立即收到 20 KB 数据流，此后所有连接都能立即收到心跳。

修复：
  1) 显式置 DTR=True / RTS=False（CDC 常见要求）；
  2) 先主动发一帧 GCS HEARTBEAT + PARAM_REQUEST_LIST 触发飞控推流；
  3) wait_heartbeat 带重试（最长 timeout 秒）。

本模块只做连接与触发，**不写任何飞控参数、不解锁、不重启**。
"""
from pymavlink import mavutil

DEFAULT_PORT = 'COM25'
DEFAULT_BAUD = 115200  # CDC-ACM 虚拟串口，实际忽略


def connect(port=DEFAULT_PORT, baud=DEFAULT_BAUD, timeout=15):
    """返回 (mavutil 连接对象, heartbeat 消息)；失败返回 (None, None)。"""
    try:
        m = mavutil.mavlink_connection(port, baud=baud)
    except Exception as e:
        print('[FAIL] 打开 %s 失败: %r' % (port, e))
        return None, None

    # 1) CDC 流控：有些驱动需要 DTR 置位才推送数据
    try:
        m.port.setDTR(True)
        m.port.setRTS(False)
    except Exception:
        pass

    ml = mavutil.mavlink
    # 2) 主动触发飞控推流（GCS 心跳不影响飞控状态，属只读动作）
    try:
        m.mav.heartbeat_send(ml.MAV_TYPE_GCS, ml.MAV_AUTOPILOT_INVALID,
                             0, 0, 0)
        m.mav.param_request_list_send(1, 1)
    except Exception:
        pass

    # 3) 带重试等心跳
    hb = m.wait_heartbeat(timeout=timeout)
    if not hb:
        try:
            m.mav.heartbeat_send(ml.MAV_TYPE_GCS, ml.MAV_AUTOPILOT_INVALID,
                                 0, 0, 0)
        except Exception:
            pass
        hb = m.wait_heartbeat(timeout=5)
    if not hb:
        print('[FAIL] 触发后仍无 HEARTBEAT —— 请检查 USB 线材/枚举或 QGC 占用')
        m.close()
        return None, None
    return m, hb


def armed(hb):
    return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
