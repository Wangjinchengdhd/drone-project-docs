#!/usr/bin/env bash
# 链路状态速查: bash /home/jetson/slam_autostart/slam_status.sh
BASE=/home/jetson/slam_autostart
echo "===== systemd ====="
systemctl is-enabled slam-pipeline.service 2>/dev/null
systemctl is-active  slam-pipeline.service 2>/dev/null
systemctl status slam-pipeline.service --no-pager -n 0 2>/dev/null | head -6
echo
echo "===== 状态文件 ====="
cat "$BASE/run/status.txt" 2>/dev/null || echo "(无)"
echo
echo "===== 最后一次开机自检 ====="
cat "$BASE/logs/last_verify.txt" 2>/dev/null || echo "(尚无)"
echo
echo "===== 时间戳补偿量(应全为 0) ====="
grep -H 'time_offset_lidar_to_imu' \
  /home/jetson/drone_ws/install/fast_lio/share/fast_lio/config/mid360s.yaml \
  /home/jetson/fastlio_upstream/install/fast_lio/share/fast_lio/config/mid360s.yaml 2>/dev/null
echo
echo "===== 进程 ====="
ps -eo pid,etime,pcpu,cmd | grep -Ei 'livox_ros_driver2_node|fastlio_mapping|MicroXRCEAgent|odom_bridge' \
  | grep -v grep | cut -c1-150
echo
echo "===== 最近日志 ====="
tail -n 12 "$BASE"/logs/pipeline_*.log 2>/dev/null | tail -20
echo
echo "===== EKF 融合开关(应关闭, 需 COM25/QGC 直读飞控) ====="
echo "EKF2_EV_CTRL=0 已写闪存; 本脚本不读取、不修改飞控参数"
