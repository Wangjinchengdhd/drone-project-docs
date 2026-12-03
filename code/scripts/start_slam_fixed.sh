#!/bin/bash
# 时间戳自动标定 + 启动上游 FAST-LIO2
#
# 2026-11-20 修订：标定改用 rosbag2 录包 + 离线「去畸变可行性」扫描。
#   旧的 calib_ts_offset.py 用 rclpy.spin_once 单线程实时订阅大点云，
#   回调积压使 recv 严重滞后，把点云管线延迟误判为 0.69s 时钟差，
#   写入配置后反而破坏了本来就对齐的时间戳。
#   新标定不依赖时钟模型：扫描哪个 OFFSET 能让 FAST-LIO 在处理每帧时
#   拿到最多的对应 IMU；录包不完整 / 标定失败一律拒绝启动。
source /opt/ros/humble/setup.bash
source /home/jetson/livox_lidar_driver/ws_livox/install/setup.bash
export ROS_DOMAIN_ID=99

echo '=== 0. 检查 CPU 锁频（未锁频时 FAST-LIO 会降到 <1 Hz、位姿滞后 >1 s）==='
MAXF=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq 2>/dev/null || echo 0)
CURF=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || echo 0)
if [ "$MAXF" -gt 0 ] && [ "$CURF" -lt $((MAXF * 98 / 100)) ]; then
  echo "  [WARN] 当前 ${CURF} kHz < 最大 ${MAXF} kHz，锁频未生效"
  if sudo -n /usr/bin/jetson_clocks > /dev/null 2>&1; then
    CURF=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq)
    echo "  [OK] 已临时补锁频 -> ${CURF} kHz"
  else
    echo '  请手动执行: sudo jetson_clocks  （开机自启服务 jetson-clocks.service 会自动完成）'
    echo '  ★ 未锁频时 FAST-LIO 吞吐不足，位姿滞后 1s+，bridge 的 250ms 门限必拒'
  fi
else
  echo "  [OK] 6 核已锁在 ${CURF} kHz（开机自启服务 jetson-clocks.service 生效）"
fi

UP_WS=/home/jetson/fastlio_upstream
SRC_YAML=$UP_WS/src/FAST_LIO/config/mid360s.yaml
INST_YAML=$UP_WS/install/fast_lio/share/fast_lio/config/mid360s.yaml
CALIB=/home/jetson/slam_scripts/calib_ts_offset_bag.py
BAG=/tmp/ts_calib_bag

echo '=== 1. 检查 Livox 驱动 ==='
if ! pgrep -f '[l]ivox_ros_driver2_node' > /dev/null; then
  echo '驱动未运行，启动中'
  nohup ros2 launch livox_ros_driver2 msg_MID360s_launch.py xfer_format:=1 > /tmp/livox_auto.log 2>&1 < /dev/null &
  sleep 16
else
  echo '驱动已在运行'
fi
pgrep -af '[l]ivox_ros_driver2_node' | head -1 | cut -c1-40

echo
echo '=== 2. 标定时间戳偏移（rosbag2 录包 + 离线扫描） ==='
rm -rf "$BAG"
# 注意: ros2 bag record 的 -d 是「分片时长」不是总时长，必须用 timeout 限时
timeout -s INT -k 3 12 ros2 bag record -o "$BAG" -s sqlite3 \
  --max-cache-size 200000000 /livox/imu /livox/lidar > /tmp/ts_calib_record.log 2>&1
OUT=$(python3 "$CALIB" "$BAG/*.db3")
echo "$OUT"
# 只取「行首」的 OFFSET= 行，避免匹配到诊断文本里的「最优 OFFSET=」
OFF=$(echo "$OUT" | grep -oE '^OFFSET=[-0-9.]+' | tail -1 | cut -d= -f2)
if ! [[ "$OFF" =~ ^-?[0-9]+([.][0-9]+)?$ ]]; then
  echo "标定输出异常: [$OFF]，拒绝启动（避免把多行/非法值写进配置）"
  rm -rf "$BAG"
  exit 1
fi
echo "OFFSET=$OFF"
rm -rf "$BAG"

echo
echo '=== 3. 写入配置（源码 + 安装两处） ==='
for f in "$SRC_YAML" "$INST_YAML"; do
  sed -i -E "s/^([[:space:]]*)time_offset_lidar_to_imu:.*/\1time_offset_lidar_to_imu: ${OFF}/" "$f" || exit 1
done
grep -n 'time_offset_lidar_to_imu' "$INST_YAML"
if ! grep -q "time_offset_lidar_to_imu: ${OFF}" "$INST_YAML" || \
   ! grep -q "time_offset_lidar_to_imu: ${OFF}" "$SRC_YAML"; then
  echo '配置写入校验失败，终止'
  exit 1
fi

echo
echo '=== 4. 启动上游 FAST-LIO2 ==='
pkill -9 -f '[f]astlio_mapping' 2>/dev/null
sleep 3
source $UP_WS/install/setup.bash
nohup ros2 run fast_lio fastlio_mapping --ros-args --params-file "$INST_YAML" > /tmp/fastlio_upstream.log 2>&1 < /dev/null &
sleep 18

echo
echo '=== 5. 验证 ==='
pgrep -af '[f]astlio_mapping' | head -1 | cut -c1-40
echo '--- 频率 ---'
timeout 14 ros2 topic hz /Odometry --window 25 2>&1 | grep -E 'average rate|min:' | tail -2
echo '--- 位姿 ---'
timeout 6 ros2 topic echo /Odometry --field pose.pose.position --once 2>/dev/null | head -4
echo '--- 日志 ---'
tail -3 /tmp/fastlio_upstream.log
