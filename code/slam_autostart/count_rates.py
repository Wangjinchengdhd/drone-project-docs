#!/usr/bin/env python3
"""进程内到达率计数: /livox/imu 与 /Odometry。

注意(2026-11-24 教训): 不要在本脚本里订阅 /livox/lidar(CustomMsg)。
CustomMsg 每帧数百 KB, rclpy 的 C->Python 消息转换极慢, 单线程执行器会被
它独占, 连 IMU 计数都被饿死(实测 200Hz IMU 只数出 6.6Hz 假象)。
点云频率请用 rosbag2 帧计数(如 slam_boot_verify.sh)或 C++ 工具测量。
"""
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0

rclpy.init()
n = rclpy.create_node("rate_counter")

qos_be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
counts = {"imu": 0, "odom": 0}

n.create_subscription(Imu, "/livox/imu", lambda m: counts.__setitem__("imu", counts["imu"]+1), qos_be)
n.create_subscription(Odometry, "/Odometry", lambda m: counts.__setitem__("odom", counts["odom"]+1), qos_be)

t0 = time.time()
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.2)
dt = time.time() - t0
print("DUR=%.1fs" % dt)
for k, v in counts.items():
    print("RATE_%s=%.2f Hz  (n=%d)" % (k, v/dt, v))
n.destroy_node()
rclpy.shutdown()
