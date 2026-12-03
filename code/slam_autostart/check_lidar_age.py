#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""各读取一帧 /livox/imu 与 /livox/lidar, 输出 header.stamp 相对系统时钟的滞后(ms)。

用途: 开机/重建链路时, 在把数据喂给 FAST-LIO 「之前」校验雷达输入时基。
2026-11-24 根因确认: Livox 驱动新启动后, IMU 时间戳约 14s 内收敛到 0,
但「点云」时间戳收敛更晚 —— 若 IMU 一达标立刻启动 FAST-LIO, 点云与 IMU
在 FAST-LIO 内部时间基不一致, 会进入持续 0.78Hz 的退化态且不自愈。
因此必须 IMU 与点云两路时基都达标才放行 FAST-LIO。
只各订一帧、QoS depth=1, 不会造成 rclpy 回调积压伪影。
"""
import sys
import time

import rclpy
from sensor_msgs.msg import Imu

rclpy.init()
node = rclpy.create_node('slam_lidar_age_probe')
ages = {}


def mk_cb(key):
    def cb(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ages[key] = time.time() - stamp
    return cb


node.create_subscription(Imu, '/livox/imu', mk_cb('imu'), 1)

lidar_ok = True
try:
    from livox_ros_driver2.msg import CustomMsg
    node.create_subscription(CustomMsg, '/livox/lidar', mk_cb('lidar'), 1)
except Exception:
    lidar_ok = False

t0 = time.time()
while time.time() - t0 < 6.0 and ('imu' not in ages or (lidar_ok and 'lidar' not in ages)):
    rclpy.spin_once(node, timeout_sec=0.2)

node.destroy_node()
rclpy.shutdown()

if 'imu' not in ages:
    print('NO_MSG')
    sys.exit(2)

print('IMU_AGE_MS=%.1f' % (ages['imu'] * 1000.0))
if lidar_ok and 'lidar' in ages:
    print('LIDAR_AGE_MS=%.1f' % (ages['lidar'] * 1000.0))
else:
    print('LIDAR_AGE_MS=NA')
sys.exit(0)
