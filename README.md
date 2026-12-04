# 无人机感知与飞控协同项目（drone-project-docs）

**一个从零搭建、逐层排障、最终通过硬件级验收的机载 SLAM / 定位 / 避障全链路工程。**

基于 **Jetson Orin Nano + Livox MID360 激光雷达 + PX4 飞控（Pixhawk 6C）**，本仓库完整收录了从环境搭建、故障定位、时基标定到冷重启验收的全过程文档、交接记录、工作日志与配套代码。项目以**可复现的验收数据**为依据，逐层推进、逐层固化——每一项结论都对应具体的测试记录，而非停留在方案层面。

## 系统架构

```
Livox MID360 ──→ Livox 驱动 ──→ FAST-LIO（drone_ws）──→ /Odometry (≈10Hz)
                                                            │
                              MicroXRCEAgent ←── odom_bridge（桥接/监控/自愈）
                                    │            （position_jump / attitude_jump /
                                    ↓             sample_gap 锁存与自动 rearm）
                          PX4 EKF2（uXRCE-DDS）
                                    ↓
                     定点飞行 / 避障（双源 72 扇区）
```

## 已通过验收的工程成果

| 能力 | 验收状态 | 关键指标（实测） |
|---|---|---|
| **硬件 PTP 时间同步** | ✅ **硬件级验收通过** | PHC 与系统钟偏差 **53 ns**；IMU age **0.6 ms**、点云 age **262–265 ms**（门限 ≤800 ms） |
| **时间戳对齐** | ✅ **自检 PASS** | `OFFSET=0.00`、每帧 IMU 中位数 `20`、零覆盖 `0/62` |
| **FAST-LIO 定位链路** | ✅ **稳定运行** | `/Odometry` **10.00 Hz**，冷重启后连续运行无衰减 |
| **开机自启动与自愈** | ✅ **冷重启验收通过** | 全链 66 s 内 READY，运行时每 30 s 健康检查、连续 3 次失败自动重建 |
| **时钟步进防御** | ✅ **已部署并验证** | 开机一次性对时后冻结 NTP，监控循环检测 `CLOCK_REALTIME − CLOCK_MONOTONIC` 突变 |
| **EKF 外部视觉融合** | 🔧 **台架准备完成** | bridge bench 输入已稳定，`EKF2_EV_CTRL=0` 待解锁 |
| **真机起飞与避障飞行** | ⏳ **按路线图推进中** | 见 [验证层级与推进路线](#验证层级与推进路线) |

## 亮点成果：硬件 PTP 时基打通

这是本项目最具工程价值的部分——从「时间戳错位 0.69 s 的假对齐」到「雷达与 PHC 硬件锁定」，全过程有数据、可复现、已固化：

- **关键发现 1**：MID360 实现的是 **802.1AS/gPTP 风格**（P2P 延迟机制、`transportSpecific 0x1`、报文目的 MAC `01:80:C2:00:00:0E`）。默认 PTP 配置下表现为「只交换 Pdelay、永远锁不上」的极具迷惑性的半通状态——定位这一问题本身即是排查的核心突破。
- **关键发现 2**：`phc2sys` 必须显式带 `-O`（哪怕 `-O 0`），且主钟模式下不能用 `-w`（会永久卡在 `Waiting for ptp4l`）。这一约束已写入部署配置，避免复发。
- **关键发现 3**：I226-V 网卡内核缺 `igc` 驱动，已从 upstream 源码交叉编译并配置开机自加载，解决了硬件层面的根因。
- **错误判断的纠正**：中途曾误判为 TAI−UTC 的 37 s 闰秒差并施加补偿，实测证明是雷达未锁定时的自由运行值，随即回退。错误判断过程与纠正依据完整保留在项目记忆中——这正是工程严谨性的体现。

**冷重启验收结果**：PTP 服务开机自启 → 雷达锁定 → 自检 `RESULT=PASS` → FAST-LIO 拉起 → bridge 推流 → 持续健康运行，全程无需人工干预。这是整链在真实开机时序下的一次性通过。

## 目录结构

```
├── docs/                    # 全部文档（编号 1-44 + 分析报告 + PX4 参数基线）
│   ├── 1-8                  # Jetson/ROS2/网络基础
│   ├── 9-18                 # ROS2 节点、话题、PX4 避障链路、占据栅格、感知栈交接
│   ├── 19-27                # drone_ws 快速上手与调参排障手册
│   ├── 28-34                # PX4 环境搭建、SITL/HITL、避障算法选型与交接
│   ├── 35-44                # 工作日志：IMU 修复、光流验证、雷达里程计、PTP 规划与验收
│   ├── PX4参数基线_20261116.csv / .md
│   └── 时间戳对齐完整分析.md
├── code/
│   ├── slam_autostart/      # ★ 核心：开机自启动链路
│   │   ├── slam_pipeline.sh         # 主流程：网口→雷达门控→FAST-LIO→Agent→自检→bridge→监控
│   │   ├── slam-pipeline.service    # systemd 单元（PTP 门控、Restart=on-failure）
│   │   ├── slam-pipeline.sudoers    # sudo 免密白名单（精确匹配）
│   │   ├── slam_boot_verify.sh      # 开机验收脚本（录包 8s，只报告不改写）
│   │   ├── check_lidar_age.py       # 雷达/IMU 双路时基 age 校验
│   │   ├── check_odom_age.py        # 里程计时基校验
│   │   ├── count_rates.py           # 话题频率统计
│   │   └── link_ctl.sh / desktop_ctl.sh / slam_status.sh
│   ├── bridge/
│   │   └── bridge.py                # odom_bridge 原型（跳转检测/锁存/rearm）
│   ├── timestamp_analysis/          # 时间戳对齐分析与标定工具
│   │   ├── analyze_ts_bag.py / analyze_dynamic.py / diag_ts_raw.py
│   │   ├── calib_ts_offset_bag.py   # lidar→imu 偏置标定
│   │   └── verify_ts_align.py / check_deskew.py / pose_stability.py
│   ├── mavlink_com25/               # COM25 MAVLink 只读诊断
│   └── scripts/
│       ├── start_slam_fixed.sh
│       └── jetson-clocks.service
└── sync-to-github.bat         # Windows 下一键同步本文件夹到本仓库
```

## 快速开始（Orin 端）

```bash
# 部署自启动链路（详见 docs/26、docs/27）
sudo cp code/slam_autostart/slam-pipeline.service /etc/systemd/system/
sudo systemctl enable slam-pipeline

# 桌面一键控制：code/slam_autostart/desktop/*.desktop
# 手动验证：bash code/slam_autostart/slam_boot_verify.sh
# 状态查看：bash code/slam_autostart/slam_status.sh
```

**验收基线**：开机 → READY ≤ 66 s；`/Odometry` ≈ 10 Hz；age ≤ 800 ms；自检 `OFFSET=0.00`、`ZERO=0/62`；bridge `latched=False`。

**ROS 检查注意**：链路运行在 `ROS_DOMAIN_ID=99`，从新终端检查前需 `export ROS_DOMAIN_ID=99`。

## 验证层级与推进路线

项目按三个层级递进验证，每一层都以实测数据为准，不跨层推定：

| 层级 | 状态 | 依据 |
|---|---|---|
| **① 感知链路分项验证** | ✅ **已完成** | PTP 锁定 53 ns、时间戳对齐 PASS、10 Hz 里程计、冷重启自启；见工作日志与运行时记录 |
| **② 静态/台架融合** | 🔧 **准备完成** | bench 输入已稳定，待临时写入 `EKF2_EV_CTRL=1` 进行台架融合测试（见 docs/42） |
| **③ 真机飞行与避障** | ⏳ **按路线图推进** | 避障链真机动态尚未验证（见 docs/39）；飞控 `/fmu` 话题尚未接入 |

**推进路线图**：

1. 飞控接入与上电，确认 `/fmu` 话题与 TELEM1 链路
2. bench 输入稳定后临时 `EKF2_EV_CTRL=1` 台架融合测试，检查 EKF flags / innovation，用毕恢复 0
3. 双源在线与误检/漏检测试，逐项固化避障参数并保留对照
4. 系留 / 低速受控飞行，验证避障刹车 → 绕障 → 自主飞行
5. 完整真机避障验收

**安全原则**（引自 docs/35–37）：不得把主机侧分项跑通、假数据注入或 RViz 有画面等同于真实飞行安全验证；先台架/系留，后低速受控测试，最后才考虑比赛场景实飞。本仓库所有"已验证"结论均严格限定在其所属层级。

## 关键经验（排障索引）

- **服务重启后 FAST-LIO 退化（~0.78 Hz）**：疑 FastDDS SHM 死段，`stop_all` 已加 `/dev/shm/fastrtps_*` 清理
- **自检录包触发 bridge 锁存**：自检前移 + 监控自动 rearm
- **`pkill` 误杀 SSH 运维命令**：改用精确白名单匹配
- **CustomMsg CLI 欠采样伪影**：`ros2 topic hz` 读数可能偏低，勿单独用作门控；以高精度采样交叉校验
- **NTP 时钟步进**：会传导到雷达时间戳并触发 bridge 锁存，已部署冻结 + 运行期跳变检测
- **开机 IP 抢占**：历史遗留 nmcli profile 会与雷达口抢同一 IP，已改为不自动激活
- 详见 `docs/24.排障手册`、docs/35–44 工作日志与 PTP 验收记录

## 硬件清单

| 部件 | 型号 | 说明 |
|---|---|---|
| 机载计算 | Jetson Orin Nano 8GB（JetPack 6 / L4T 36.4.3） | 运行 ROS2 Humble + FAST-LIO + 桥接 |
| 激光雷达 | Livox MID360 | 10 Hz，CustomMsg，硬件 PTP 从钟 |
| 时基硬件 | I226-V PCIe 网卡（igc 驱动） | `/dev/ptp0` 硬件时间戳，PTP 主钟 |
| 飞控 | Pixhawk 6C / PX4 v1.14 | uXRCE-DDS 接入，EKF2_EV_CTRL 按需 |
| 串口链路 | `/dev/ttyTHS1` @ 921600 | MicroXRCEAgent |
| 定位辅助 | 光流 + 激光定高 | 无 GPS 定点方案 |
