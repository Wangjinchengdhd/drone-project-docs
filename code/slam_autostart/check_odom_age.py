#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""读取一帧 /Odometry, 输出 header.stamp 相对系统时钟的滞后(ms)。

只订一帧、QoS depth=1, 不做连续订阅, 因此不会重现 11-20 那个
「单线程 spin_once 连续收 200Hz IMU + 大点云导致回调积压」的伪影。
"""
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node('slam_odom_age_probe')
box = []


def cb(msg):
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    box.append(time.time() - stamp)


sub = node.create_subscription(Odometry, '/Odometry', cb, 1)
t0 = time.time()
while time.time() - t0 < 5.0 and not box:
    rclpy.spin_once(node, timeout_sec=0.2)

node.destroy_node()
rclpy.shutdown()

if not box:
    print('NO_MSG')
    sys.exit(2)

print('AGE_MS=%.1f' % (box[0] * 1000.0))
sys.exit(0)
