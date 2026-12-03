# 无人机感知与飞控协同项目（drone-project-docs）

基于 **Jetson Nano + Livox MID360 激光雷达 + PX4 飞控（Pixhawk 6C）** 的机载 SLAM / 定位 / 避障全链路项目。本仓库包含全部设计文档、交接记录、工作日志与配套代码。

## 系统架构

```
Livox MID360 ──→ Livox 驱动 ──→ FAST-LIO（drone_ws）──→ /Odometry
                                                            │
                              MicroXRCEAgent ←── odom_bridge（桥接/监控/自愈）
                                    │            （position_jump / attitude_jump /
                                    ↓             sample_gap 锁存与自动 rearm）
                          PX4 EKF2（uXRCE-DDS）
                                    ↓
                     定点飞行 / 避障（双源 72 扇区）
```

- **时基对齐**：雷达与 IMU 时间戳对齐，`time_offset_lidar_to_imu=0.00` 固化校验，双路时基 age 门控（≤800ms）
- **自启动**：`slam-pipeline.service`（systemd）开机自动拉起全链路，目标全流程 ≤ 1 分钟
- **硬件 PTP 规划**：I226 网卡 + ptp4l/phc2sys，目标主从锁 ±10µs（实施规划见文档 44）

## 目录结构

```
├── docs/                    # 全部文档（编号 1-44 + 分析报告 + PX4 参数基线）
│   ├── 1-8                  # Jetson/ROS2/网络基础
│   ├── 9-18                 # ROS2 节点、话题、PX4 避障链路、占据栅格、感知栈交接
│   ├── 19-27                # drone_ws 快速上手与调参排障手册
│   ├── 28-34                # PX4 环境搭建、SITL/HITL、避障算法选型与交接
│   ├── 35-44                # 工作日志：IMU 修复、光流验证、雷达里程计、飞控参数记忆卡、PTP 规划
│   ├── PX4参数基线_20261116.csv / .md
│   └── 时间戳对齐完整分析.md
├── code/
│   ├── slam_autostart/      # ★ 核心：开机自启动链路（部署于 Nano /home/jetson/slam_autostart/）
│   │   ├── slam_pipeline.sh         # 主流程：网口→雷达门控→FAST-LIO→Agent→自检→bridge→监控
│   │   ├── slam-pipeline.service    # systemd 单元（Restart=on-failure, StartLimitBurst=6）
│   │   ├── slam-pipeline.sudoers    # sudo 免密白名单
│   │   ├── slam_boot_verify.sh      # 开机验收脚本
│   │   ├── check_lidar_age.py       # 雷达/IMU 双路时基 age 校验
│   │   ├── check_odom_age.py        # 里程计时基校验
│   │   ├── count_rates.py           # 话题频率统计
│   │   ├── link_ctl.sh / desktop_ctl.sh / slam_status.sh   # 链路控制与状态
│   │   └── desktop/                 # Nano 桌面一键启动/停止/重启/状态入口
│   ├── bridge/
│   │   └── bridge.py                # odom_bridge 原型（跳转检测/锁存/rearm）
│   ├── timestamp_analysis/          # 时间戳对齐分析与标定工具
│   │   ├── analyze_ts_bag.py / analyze_dynamic.py / diag_ts_raw.py
│   │   ├── calib_ts_offset_bag.py   # lidar→imu 偏置标定
│   │   ├── verify_ts_align.py / check_deskew.py / pose_stability.py
│   ├── mavlink_com25/               # COM25 MAVLink 只读诊断（参数读取/保存/EV融合开关）
│   └── scripts/
│       ├── start_slam_fixed.sh      # 手动启动 SLAM 链路
│       └── jetson-clocks.service    # Jetson 锁频服务
└── sync-to-github.bat         # Windows 下一键同步本文件夹到本仓库
```

## 快速开始（Nano 端）

```bash
# 部署自启动链路（详见 docs/26、docs/27）
sudo cp code/slam_autostart/slam-pipeline.service /etc/systemd/system/
sudo systemctl enable slam-pipeline

# 桌面一键控制：code/slam_autostart/desktop/*.desktop
# 手动验证：bash code/slam_autostart/slam_boot_verify.sh
```

健康基线：开机 → READY ≤ 60s，`/Odometry` ≈ 10Hz，age ≤ 800ms，bridge `latched=False`，自检 `OFFSET=0.00`。

## 硬件清单

| 部件 | 型号 | 说明 |
|---|---|---|
| 机载计算 | Jetson Nano（无 RTC 电池） | 运行 ROS2 + FAST-LIO + 桥接 |
| 激光雷达 | Livox MID360 | 192.168.1.x 网段，CustomMsg |
| 飞控 | Pixhawk 6C / PX4 v1.14 | uXRCE-DDS 接入，EKF2_EV_CTRL 按需 |
| 串口链路 | /dev/ttyTHS1 @ 921600 | MicroXRCEAgent |
| 定位辅助 | 光流 + 激光定高 | 无 GPS 定点方案 |

## 关键经验（排障索引）

- **服务重启后 FAST-LIO 退化（~0.78Hz）**：疑 FastDDS SHM 死段，`stop_all` 已加 `/dev/shm/fastrtps_*` 清理
- **自检录包触发 bridge 锁存**：自检前移 + 监控自动 rearm
- **pkill 误杀 SSH 运维命令**：改用精确白名单匹配
- **CustomMsg CLI 欠采样伪影**：`ros2 topic hz` 读数偏低属正常，勿用作门控
- **NTP 时钟步进**：会引起 bridge position_jump 锁存（防御待办）
- 详见 `docs/24.排障手册` 与各编号工作日志
