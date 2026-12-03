#!/usr/bin/env python3
# 一次性诊断: 比较三个话题 header.stamp 与订阅端墙上时钟, 定位 1.3s 滞后来源
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node('stamp_age_diag')
got = {}


def mk(name):
    def cb(msg, name=name):
        s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if name not in got:
            got[name] = (time.time(), s)
    return cb


subs = [
    node.create_subscription(Imu, '/livox/imu', mk('/livox/imu'), 10),
    node.create_subscription(Odometry, '/Odometry', mk('/Odometry'), 10),
]
try:
    from livox_ros_driver2.msg import CustomMsg
    subs.append(node.create_subscription(CustomMsg, '/livox/lidar', mk('/livox/lidar'), 10))
except Exception as e:
    print('WARN lidar msg type import failed: %s' % e)

t0 = time.time()
while time.time() - t0 < 12 and len(got) < 3:
    rclpy.spin_once(node, timeout_sec=0.2)

print('wall_now=%.3f' % time.time())
for k in ['/livox/imu', '/livox/lidar', '/Odometry']:
    if k in got:
        recv, s = got[k]
        print('%-14s stamp=%.3f  age_at_recv=%.3fs' % (k, s, recv - s))
    else:
        print('%-14s NO MESSAGE' % k)
node.destroy_node()
rclpy.shutdown()
