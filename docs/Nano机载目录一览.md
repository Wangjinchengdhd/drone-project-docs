# Nano / Orin 机载目录一览

> **用途**：快速定位「我要改的东西放在哪」。先看第 0 节速查表，按目的直接跳目录；第 1 节是精简树；第 2 节是全量一级目录表；第 6 节列出最容易找错地方的陷阱。
>
> **扫描对象**：`jetson@172.8.35.30`，家目录 `/home/jetson`（下文的 `~`）。
> **扫描方式**：SSH 只读遍历（`ls` / `find` / `du` / `grep` / `cat` / `ip` / `nmcli`）。扫描阶段只读；随后按用户确认做了一次**可还原的归档清理**（见 §0、§6.11），全程 `mv`、未用 `rm`。
> **扫描时刻**：设备本地时钟 `2026-12-03 16:46`，开机时间 `2026-12-03 16:05:41`；开发机为 `2026-12-04 17:54`。两者不一致是 `ntp-once` 开机对时一次后冻结时钟的设计所致，判断时间线请用 `journalctl -u <svc> -b` 与 `/proc/uptime`，不要用文件 mtime 跨机比较。
> **追加变更 1**：2026-12-04 18:00 前后按确认范围归档 18 个移动单元（22 个文件/链接），本索引已同步更新（§6.11）。
> **★ 追加变更 2（目录归类，2026-12-04 18:40）**：按 `docs/Nano目录归类规划_20261204.md` 的**范围 1** 执行了目录归类，把 15 个非运行链路项 `mv` 进 4 个新建分类夹。**8 个运行链路目录、2 个含 restore.sh 的归档、XDG 目录、隐藏目录、4 项待确认目录全部原位不动**。完整映射见 §0.1；一键还原 `bash ~/目录整理_20261204/restore.sh`。下文速查表/目录树/表格中的旧路径已同步为新路径。
> **事实边界**：以下路径均对应台架验证状态，bench 模式、`EKF2_EV_CTRL=0` 未解锁、未实飞。
> **脱敏提醒**：本文含内网 IP 与设备路径，若推送到公开仓库请先脱敏。

---

## 0. 30 秒速查：我要找 X → 去这里

| 我要做…… | 去这个路径 | 说明 |
|---|---|---|
| 改**开机自启主逻辑** | `~/slam_autostart/slam_pipeline.sh` | systemd 实际执行的脚本（当前为方案二 retry 版） |
| 看**当前链路状态** | `~/slam_autostart/run/status.txt`；`bash ~/slam_autostart/slam_status.sh` | `STATE=READY` / `FAILED`、age、时基 |
| 看**运行日志** | `~/slam_autostart/logs/` | `pipeline_*.log`、`fastlio.log`、`livox.log`、`agent.log`、`bridge.log`、`*.prev` |
| 看**开机自检结论** | `~/slam_autostart/logs/last_verify.txt`、`boot_verify_*.log` | `RESULT=PASS / FAIL`、`ZERO=x/y` |
| 跑**开机完整性断言** | `bash ~/slam_autostart/assert_boot_ready.sh` | 15 项固化检查 |
| 跑**独立录包复核时间戳** | `~/slam_autostart/slam_boot_verify.sh` | 开机或链路重建后自动录包 |
| **回滚**旧版主管脚本 | `~/slam_autostart/slam_pipeline.sh.bak_before_fastlio_retry_20261204` | 唯一保留的基线（md5 `2a9c79ff…`），见 3.1 |
| 找**已清理的旧脚本**（可还原） | `~/cleanup_archive_20261204/` | `MANIFEST.md` 逐项清单 + `restore.sh` 一键还原；22 个文件/链接 |
| 点**桌面一键按钮**（整链启停） | `~/Desktop/无人机链路控制/*.desktop` | 6 个 `.desktop` → `desktop_ctl.sh` → `link_ctl.sh`；2026-12-04 起控制**硬件 PTP 整链 5 服务**（见 3.1） |
| **回滚**整链一键启停改造 | `~/backup_ptp_oneclick_20261204/restore.sh` | 还原改造前的 6 按钮 + `link_ctl.sh` + `desktop_ctl.sh` + sudoers 白名单 |
| 改 **FAST-LIO 参数（实际生效）** | `~/drone_ws/src/01_slam/fastlio2/config/mid360s.yaml` | 改源码后需 `colcon build` 才会同步到 `install/`；运行时读的是 `install/` 副本 |
| 改 **FAST-LIO launch** | `~/drone_ws/src/01_slam/fastlio2/launch/fastlio_mid360s.launch.py` | 另有 `mapping.launch.py` |
| 改**雷达 IP / 点云配置** | `~/livox_lidar_driver/ws_livox/src/livox_ros_driver2/config/MID360s_config.json` | 同目录还有 `MID360_config.json`、`HAP_config.json` 等 |
| 改**雷达启动脚本** | `~/livox_lidar_driver/*.sh` | `run_driver.sh` / `build_driver.sh` / `check_lidar.sh` / `check99.sh` / `run_rviz.sh` / `topic_info.sh` |
| 改**避障 / 栅格地图** | `~/drone_ws/src/06_perception/occupancy_grid/` | `config/voxel.yaml`、`launch/voxel.launch.py` |
| 改**一键启停（手动调试全家桶）** | `~/drone_ws/system/scripts/` + `~/drone_ws/DRONE_SCRIPTS_GUIDE.md` | `start_drone.sh` / `stop_drone.sh` / `slam_rviz.sh` / `lidar_view.sh` |
| 找**全部 ROS 源码包** | `~/drone_ws/src/` | 按 `01_slam`…`07_payload` 分类，见 3.2 |
| 找**上游纯净 FAST-LIO（对照用）** | `~/fastlio_upstream/src/FAST_LIO/` | **不要 source 这个工作区**，会把 `fast_lio` 解析错 |
| 跑 **PX4 手工台架整链** | `~/px4_msgs_b405d755_ws/chain/` | `start.sh` / `status.sh` / `stop.sh` / `README.md`；不注册 systemd |
| 改 **PTP 主钟参数** | `/etc/linuxptp/ptp4l-gm.conf` | L2 / P2P / `transportSpecific 0x1` / `-O 0`，参数铁律见 docs/46 |
| 改**开机对时策略** | `/usr/local/sbin/ntp_once.sh` | 开机对一次时后停用 timesyncd |
| 改**自启动服务单元** | `/etc/systemd/system/{slam-pipeline,ptp4l-gm,phc2sys-gm,ntp-once,jetson-clocks}.service` | 5 个自定义单元 |
| 改**开机加载 igc 驱动** | `/etc/modules-load.d/igc.conf` | 内容仅 `igc` |
| **重编 I226 (igc) 驱动** | `~/igc_build/` | `igc.ko`、源码、`Makefile`；补过 `igc_xdp.c/h` |
| 改**雷达网口静态 IP** | `/etc/NetworkManager/system-connections/Wired connection 1.nmconnection` | **不是** `livox-mid360s.nmconnection`，见 6.5 |
| 找 **MicroXRCEAgent** | 可执行：`/usr/local/bin/MicroXRCEAgent`；源码：`~/tools/Micro-XRCE-DDS-Agent/` | 串口 `/dev/ttyTHS1` 921600 |
| 做**时间戳分析 / 标定** | `~/slam_scripts/` | `verify_ts_align.py`、`calib_ts_offset*.py`、`check_deskew.py` 等 |
| 找**录包** | `~/数据_录包/rosbag/slam_test_1/`（264M）、`~/数据_录包/diag_bag_A/`（336M） | `.db3` + `metadata.yaml`；归类前在 `~/rosbag/` |
| 找**尺度/稳定性测试结果** | `~/数据_录包/test_results/scale_test/`、`~/数据_录包/scale_test_results/` | `summary.txt` + `odometry.csv` |
| 做**系统快照** | 脚本 `~/运维工具/snapshot/jetson_snapshot.sh` → 输出 `~/运维工具/snapshots/` | 现有 `jetson_snapshot_20261126_141203.txt` |
| 找**历史脚本归档** | `~/历史归档/scripts_archive/2026-11/` | NoMachine 修复、CH341 驱动源码、xrce 探针 |
| 找**第三方/学习源码** | `~/参考资料/{learning,jetcam,jetson-gpio}/` | 系统包 `jetcam`/`Jetson.GPIO` 装在 dist-packages，移动源码不影响 import |
| **一键还原目录归类** | `bash ~/目录整理_20261204/restore.sh` | `MANIFEST.md` 15 项 + `mapping.txt`；还原后 4 分类夹若空会 rmdir |
| 找**源码备份（重构前）** | `~/drone_ws/backup/` | `mid360s_before_scanpub_fix_*`、`fast_lio_before_rebuild_*` |
| 找**ROS 系统安装** | `/opt/ros/humble/setup.bash` | 所有脚本第一行都 source 它 |

## 0.1 目录归类映射（2026-12-04，范围 1）

把 15 个非运行链路项按用途收进 4 个新建分类夹。下表是**旧路径 → 新路径**的完整对照；一键还原 `bash ~/目录整理_20261204/restore.sh`（清单 `MANIFEST.md`、映射 `mapping.txt`）。

| 分类夹 | 归入项（旧 `~/X` → 新 `~/分类夹/X`） |
|---|---|
| `数据_录包/` | `rosbag`、`diag_bag_A`、`scale_test_results`、`test_results` |
| `运维工具/` | `snapshot`、`snapshots`、`journal_before_reboot.txt`、`linuxptp_3.1.1-3_arm64.deb`、`Version.txt`、`nv_devzone.desktop` |
| `历史归档/` | `scripts_archive`、`tmp_upload_archive_20261117` |
| `参考资料/` | `learning`、`jetcam`、`jetson-gpio` |

**刻意原位不动**：8 个运行链路目录（`slam_autostart`、`slam_scripts`、`drone_ws`、`livox_lidar_driver`、`px4_msgs_b405d755_ws`、`fastlio_upstream`、`igc_build`、`Desktop/无人机链路控制`——被 systemd/脚本/setup.bash 用绝对路径写死）；`cleanup_archive_20261204`、`backup_ptp_oneclick_20261204`（各自的 `restore.sh` 写死自身路径）；`hardware_hal_demo`（`/usr/local/bin/` 下 7 个软链 `dht/oled/rgb/servo/music/dht_oled/seewhat` 指向它，**归类时曾误移动导致断链，已还原**）；XDG 目录、隐藏目录；4 项待确认（`tools`、`geographiclib`、`ultralytics`、`Downloads`）、`drone_ws/backup/`。

---

## 1. 精简目录树（只列与项目相关的层级）

```text
~  (/home/jetson)
├── slam_autostart/          ★ 开机自启主管（最常用）
│   ├── slam_pipeline.sh     ★ systemd 实际执行
│   ├── slam_pipeline.sh.bak_*  历史备份（6 个）
│   ├── assert_boot_ready.sh / slam_boot_verify.sh / slam_status.sh
│   ├── link_ctl.sh / desktop_ctl.sh / slam-pipeline.service
│   ├── check_lidar_age.py / check_odom_age.py / count_rates.py
│   ├── run/                 status.txt + 4 个 .pid
│   └── logs/               131 个文件（118 个 pipeline_*.log）
├── drone_ws/                ★ 主 ROS2 工作区（实际跑的 FAST-LIO 在这）
│   ├── src/01_slam/fastlio2/        FAST-LIO 源码 + config + launch
│   ├── src/02_interfaces/drone_msgs/
│   ├── src/05_bringup/drone_bringup/
│   ├── src/06_perception/{occupancy_grid,octomap*}/
│   ├── install/  build/  log/  backup/  system/
│   └── DRONE_SCRIPTS_GUIDE.md       ★ 机载脚本操作指南
├── livox_lidar_driver/      ★ MID360 驱动
│   ├── Livox_SDK2/                  官方 SDK2 源码
│   ├── ws_livox/src/livox_ros_driver2/  ROS2 驱动 + config/*.json
│   └── *.sh / *.log
├── px4_msgs_b405d755_ws/    PX4 消息 + 手工台架整链
│   ├── src/{px4_msgs,px4_bench_bridge}/
│   └── chain/  start.sh status.sh stop.sh README.md run/
├── fastlio_upstream/        上游纯净 FAST-LIO（仅对照，不要 source）
├── igc_build/               I226 igc 驱动源码编译目录（igc.ko）
├── tools/                   Micro-XRCE-DDS-Agent 源码 + age_check.sh（待确认，原位）
├── slam_scripts/            时间戳分析/标定脚本 + 历史日志
├── hardware_hal_demo/       HAL 示例（/usr/local/bin 7 软链指向，原位不动）
├── cleanup_archive_20261204/ ★ 已清理旧/残留脚本归档（MANIFEST + restore.sh，原位）
├── backup_ptp_oneclick_20261204/ 整链一键启停改造前备份（restore.sh，原位）
├── 目录整理_20261204/        ★ 目录归类清单 + mapping + restore.sh（2026-12-04）
├── Desktop/无人机链路控制/  6 个桌面一键按钮（旧脚本副本已归档）
├── 数据_录包/  ← 归类新建   rosbag/ diag_bag_A/ test_results/ scale_test_results/
├── 运维工具/  ← 归类新建    snapshot/ snapshots/ journal_before_reboot.txt deb Version.txt nv_devzone.desktop
├── 历史归档/  ← 归类新建    scripts_archive/ tmp_upload_archive_20261117/
├── 参考资料/  ← 归类新建    learning/ jetcam/ jetson-gpio/
└── 其它（原位）：Documents Downloads geographiclib ultralytics Pictures Music Videos
          Public Templates snap thinclient_drives tmp

系统侧（不在家目录）
├── /etc/linuxptp/ptp4l-gm.conf           PTP GM 配置
├── /etc/systemd/system/*.service          5 个自启单元
├── /etc/modules-load.d/igc.conf           igc 开机加载
├── /etc/NetworkManager/system-connections/*.nmconnection  静态 IP
├── /usr/local/sbin/ntp_once.sh            开机一次性对时
├── /usr/local/bin/MicroXRCEAgent         Agent 可执行文件
├── /opt/ros/humble/                      ROS2 Humble
└── /dev/ptp0                             I226 硬件时钟
```

---

## 2. 家目录一级目录全量表（33 个非隐藏目录）

按类别分组；「大小」为 `du -sh` 实测，「文件数」为 `find -type f` 计数（仅列出前 20 名的精确值）。

### 2.1 无人机项目核心（优先看）

| 目录 | 大小 | 文件数 | 用途 / 关键内容 |
|---|---|---|---|
| `drone_ws/` | 495M | 15327 | **主 ROS2 工作区**。`src/` 按 01~07 分类；`install/setup.bash` 是运行时 source 目标；`system/scripts/` 手动启停；`DRONE_SCRIPTS_GUIDE.md` 操作指南；`backup/` 重构前备份 |
| `px4_msgs_b405d755_ws/` | 201M | 13682 | PX4 消息工作区 + `chain/` 手工台架整链（**不做开机自启**） |
| `livox_lidar_driver/` | 51M | 1285 | Livox SDK2 + `ws_livox/` ROS2 驱动 + 6 个驱动/检查脚本 |
| `fastlio_upstream/` | 364M | 677 | 上游 FAST-LIO 对照工作区，**运行中不要 source** |
| `slam_autostart/` | 1.0M | 155 | **开机自启全部资产**：主管脚本、自检、日志、pid、备份 |
| `igc_build/` | 4.0M | 62 | I226 `igc` 驱动源码编译产物（含 `igc.ko`、`igc_xdp.c/h`） |
| `tools/` | 6.8M | 240 | Micro-XRCE-DDS-Agent 源码、`age_check.sh`、`health_check.sh`、`motion_scale.*` |
| `slam_scripts/` | 92K | 14 | 时间戳对齐分析/标定脚本 + 2 份 `.log` + 2 个 `start_slam.sh.bak_*` |
| `scripts_archive/` | 28M | 1130 | **已归入** `~/历史归档/scripts_archive/`；`2026-11/` 归档：NoMachine 修复、CH341 驱动源码、`xrce_probe.sh` |

### 2.2 录包与测试结果

> 归类后：前 4 项在 `~/数据_录包/`，`snapshot`/`snapshots` 在 `~/运维工具/`；两个 `*_archive/backup_*` 目录因自带 `restore.sh` **原位不动**。

| 目录（归类后路径） | 大小 | 用途 / 关键内容 |
|---|---|---|
| `数据_录包/rosbag/` | 264M | `slam_test_1/`：`slam_test_1_0.db3` + `metadata.yaml` |
| `数据_录包/diag_bag_A/` | 336M | `diag_bag_A_0.db3` + `metadata.yaml`（独立诊断录包） |
| `数据_录包/test_results/` | 420K | `scale_test/` 下 6 组 `summary.txt` + `odometry.csv` |
| `数据_录包/scale_test_results/` | 8K | `20261119_133815/`（空结果目录） |
| `cleanup_archive_20261204/` | ~200K | **2026-12-04 清理归档**：22 个旧/残留文件（含原 `~/log/` 整目录），保留原路径结构 + `MANIFEST.md` + `restore.sh`，可一键还原（**原位**） |
| `backup_ptp_oneclick_20261204/` | ~10K | **2026-12-04 整链一键启停改造前的备份**：改造前 6 个 `.desktop`、`link_ctl.sh`、`desktop_ctl.sh`、sudoers 白名单快照 + `restore.sh` 一键还原（独立于清理归档，勿混入后者 restore；**原位**） |
| `运维工具/snapshot/` | 8K | `jetson_snapshot.sh`（快照脚本） |
| `运维工具/snapshots/` | 16K | `jetson_snapshot_20261126_141203.txt`（快照输出） |
| `目录整理_20261204/` | ~12K | **2026-12-04 目录归类元数据**：`MANIFEST.md`（15 项）+ `mapping.txt` + `restore.sh` 一键还原 |

### 2.3 桌面 / 归档 / 临时

| 目录 | 大小 | 用途 / 关键内容 |
|---|---|---|
| `Desktop/` | 120K | `无人机链路控制/` 6 个 `.desktop` 整链一键按钮（旧版脚本副本已归档）；另有 6 个系统 `.desktop` |
| `Downloads/` | 43M | `vision-0.20.0/` 源码、xorg.conf 备份、GNOME 扩展 zip、python 目录 |
| `Documents/` | 24K | NoMachine / Trae / Trae-CN 配置目录 |
| `历史归档/tmp_upload_archive_20261117/` | 48K | 避障桥接源码暂存（`obstacle_bridge.cpp*`、`LocalObstacle.msg`、`package.xml.*`）；已从 `~/` 归入 `~/历史归档/` |
| `tmp/`、`snap/`、`Public/`、`Templates/`、`thinclient_drives/` | 0~4K | 空目录 / 系统占位 |
| `Pictures/` | 4.9M | 壁纸 + 6 张 yahboom 图片 |
| `Music/` | 5.7M | `1.wav` |
| `Videos/` | 8K | `Screencasts/` |

### 2.4 学习 / 第三方库（与无人机链路无关）

> 归类后：`learning`/`jetcam`/`jetson-gpio` 在 `~/参考资料/`；`ultralytics`/`geographiclib` 为待确认项**原位不动**；`hardware_hal_demo` 因系统软链**原位不动**。

| 目录（归类后路径） | 大小 | 用途 |
|---|---|---|
| `ultralytics/` | 1.4G | YOLO 源码 + `yahboom_demo`、`runs/`、`docs/`（待确认，原位） |
| `参考资料/learning/` | 4.3M | `opencv/` 18 个教程脚本、`intel/`、`qr_code_recognition/`、`sound_start/` |
| `hardware_hal_demo/` | 1.5M | 亚博博硬件 HAL 示例（dht / oled / rgb / cli / tests），`/usr/local/bin/` 下 7 个软链 `dht/oled/rgb/servo/music/dht_oled/seewhat` 指向它 → **归类时误移动会断链，已还原，原位不动** |
| `参考资料/jetcam/` | 388K | Jetson 摄像头库源码（系统包在 `dist-packages/jetcam-0.0.0-py3.10.egg`，移动源码不影响 import） |
| `参考资料/jetson-gpio/` | 2.2M | Jetson.GPIO 库源码 + samples（系统包在 `/usr/lib/python3/dist-packages/Jetson/GPIO/`） |
| `geographiclib/` | 18M | `geoids/` 大地水准面数据（待确认，原位） |

### 2.5 家目录顶层散落文件（非目录，但需要知道）

> 归类后：下列 4 个散落文件已收进 `~/运维工具/`；`.bashrc*` 与 `Version.txt` 等系统文件不动（`Version.txt` 已归入运维工具，但仍保留 root 属主）。

| 文件（归类后路径） | 说明 |
|---|---|
| `运维工具/journal_before_reboot.txt`（97K） | 重启前 journal 快照 |
| `运维工具/linuxptp_3.1.1-3_arm64.deb`（189K） | linuxptp 安装包 |
| `.bashrc` | 第 122 行 source ROS、第 124 行 `ROS_DOMAIN_ID=99`、CUDA/PATH 等（原位） |
| `.bashrc.bak_20261117` | bashrc 备份（原位） |
| `运维工具/Version.txt`、`运维工具/nv_devzone.desktop` | 系统自带，已归入运维工具 |

---

## 3. 核心目录详解

### 3.1 `~/slam_autostart/` —— 开机自启（最高频）

`systemd` 的 `slam-pipeline.service` 里 `ExecStart=/bin/bash /home/jetson/slam_autostart/slam_pipeline.sh`，所以**这里才是运行中的版本**。

| 文件 | 作用 |
|---|---|
| `slam_pipeline.sh` | 主管脚本：环境加载 → PTP 门控 → Livox → FAST-LIO → XRCE Agent → bridge → 自检 → 健康检查；当前为方案二「FAST-LIO 局部重试」版 |
| `assert_boot_ready.sh` | 开机固化完整性断言（15 项） |
| `slam_boot_verify.sh` | 开机/重建后独立录包复核时间戳 |
| `slam_status.sh` | 链路状态速查 |
| `link_ctl.sh` / `desktop_ctl.sh` | 桌面一键按钮后端（`start/stop/restart/enable/disable/status/verify`）。`link_ctl.sh` 于 2026-12-04 升级为**硬件 PTP 整链控制器**：按依赖正序/逆序操作 `jetson-clocks` `ntp-once` `ptp4l-gm` `phc2sys-gm` `slam-pipeline` 5 服务；oneshot 持久前提（锁频/一次对时）运行期不 stop/restart；`DRY_RUN=1` 可只打印编排。免密经 `/etc/sudoers.d/slam-pipeline`（21 条精确命令） |
| `slam-pipeline.service` | 单元文件本地副本（**真正生效的在 `/etc/systemd/system/`**） |
| `check_lidar_age.py` / `check_odom_age.py` / `count_rates.py` | age / 频率探针 |
| `run/` | `status.txt` + `livox.pid` `fastlio.pid` `agent.pid` `bridge.pid` |
| `logs/` | 131 个文件：`pipeline_*.log` 118 份、`boot_verify_*.log` 3 份、`{livox,fastlio,agent,bridge}.log` 及 `.prev`、`last_verify.txt` |

**脚本备份只保留 1 个**（2026-12-04 清理后）：`slam_pipeline.sh.bak_before_fastlio_retry_20261204`，即方案二部署前的**唯一回滚基线**（md5 `2a9c79ff…`，665 行）。其余 5 个中间/重复备份、2 个 `.bak_fast_*`、2 个 `slam_scripts/start_slam.sh.bak_*`、桌面 8 个旧副本、`~/log/` 与 2 个 Livox 旧日志均已移入 `~/cleanup_archive_20261204/`，逐项清单见该目录 `MANIFEST.md`。

### 3.2 `~/drone_ws/` —— 主 ROS2 工作区

`src/` 按功能编号（这是快速找包的关键）：

| 包目录 | 内容 |
|---|---|
| `01_slam/fastlio2/` | **实际运行的 FAST-LIO**：`config/mid360s.yaml`（含多个 `.bak*`）、`launch/fastlio_mid360s.launch.py`、`rviz/`、`Log/`、`PCD/` |
| `02_interfaces/drone_msgs/` | 自定义消息 |
| `05_bringup/drone_bringup/` | `launch/{drone_all,slam,lidar_only}.launch.py`、`scripts/health_monitor.py` |
| `06_perception/occupancy_grid/` | `config/voxel.yaml`、`launch/voxel.launch.py` |
| `06_perception/octomap/` | octomap_msgs / octomap_mapping / octomap_ros |
| `03_flight/`、`04_mission/`、`07_payload/` | 空目录（预留） |

其余：`install/`（运行时 `setup.bash` 与编译后的 config 副本）、`build/`、`log/`（colcon 构建日志）、`system/systemd/drone.service`、`system/scripts/`（手动启停脚本）、`backup/`（2 份重构前备份）、`DRONE_SCRIPTS_GUIDE.md`（**必读的机载脚本指南**）。

### 3.3 `~/fastlio_upstream/` —— 上游对照

`src/FAST_LIO/` 是完整上游源码（`config/`、`launch/`、`src/`、`msg/`、`rviz/` 等）。主管脚本注释明确：**不要 source 这个工作区**，否则 `fast_lio` 包会被解析到错误位置。它只用于对照参数与排查。

### 3.4 `~/livox_lidar_driver/` —— 雷达驱动

`Livox_SDK2/`（官方 SDK2 源码 + samples）、`ws_livox/`（ROS2 工作区，`src/livox_ros_driver2/config/MID360s_config.json` 等 4 个 JSON）、以及根目录 6 个脚本和 `driver.log` / `rviz.log`。运行时 source 的是 `ws_livox/install/setup.bash`。

### 3.5 `~/px4_msgs_b405d755_ws/` —— PX4 消息与台架整链

`src/px4_msgs`（b405d755 版本消息）、`src/px4_bench_bridge`、`source_manifest.json`、`chain/`（`start.sh` / `stop.sh` / `status.sh` / `chain.py` / `monitor.py` / `README.md` / `run/`）。`chain/README.md` 明确：手工台架脚本、不注册 systemd、不改飞控、不设 EKF 参数。

### 3.6 其余工作/归档目录

- `~/igc_build/`：`igc` 驱动源码与 `igc.ko`，I226 网卡从源码编译的产物（docs/45 记录了 Makefile 空构建、补 `igc_xdp.c/h` 的坑）。
- `~/tools/Micro-XRCE-DDS-Agent/`：Agent 源码；可执行文件在 `/usr/local/bin/MicroXRCEAgent`。
- `~/slam_scripts/`：`verify_ts_align.py`、`calib_ts_offset.py`、`calib_ts_offset_bag.py`、`analyze_ts_bag.py`、`analyze_dynamic.py`、`check_deskew.py`、`diag_ts_raw.py`、`pose_stability.py`、`start_slam.sh` 及两份备份。
- `~/历史归档/scripts_archive/2026-11/`（原 `~/scripts_archive/`）：NoMachine 开机修复、CH341 串口驱动源码、`xrce_probe.sh`、`test_local.sh`。

---

## 4. 系统侧路径（不在家目录，但经常要改）

| 路径 | 内容 |
|---|---|
| `/opt/ros/humble/setup.bash` | ROS2 Humble 环境，所有脚本第一行 source |
| `/etc/linuxptp/ptp4l-gm.conf` | 硬件 PTP GM：`L2` / `P2P` / `transportSpecific 0x1` / `gmCapable 1` / `priority1 128` / 目的 MAC `01:80:C2:00:00:0E` / `time_stamping hardware` |
| `/etc/linuxptp/ptp4l.conf`、`timemaster.conf` | linuxptp 包自带默认配置（未使用） |
| `/etc/systemd/system/ptp4l-gm.service` | `ptp4l -i enP1p1s0 -f /etc/linuxptp/ptp4l-gm.conf -m`，`Restart=always` |
| `/etc/systemd/system/phc2sys-gm.service` | `phc2sys -s CLOCK_REALTIME -c /dev/ptp0 -m -O 0` |
| `/etc/systemd/system/ntp-once.service` | 调 `/usr/local/sbin/ntp_once.sh`，`RemainAfterExit=yes` |
| `/etc/systemd/system/jetson-clocks.service` | `jetson_clocks` 锁频（不锁频 FAST-LIO 会掉到 1 Hz 以下） |
| `/etc/systemd/system/slam-pipeline.service` | `ROS_DOMAIN_ID=99`、`BOOT_VERIFY=1`、`Restart=on-failure`、`RestartSec=20`；Description 明确 bench only / EKF EV fusion OFF |
| `/etc/modules-load.d/igc.conf` | 开机加载 `igc` |
| `/etc/NetworkManager/system-connections/` | 5 个连接配置，见 6.5 |
| `/usr/local/sbin/` | `ntp_once.sh` + 3 个 Nano 显示/电源脚本 + `unminimize` |
| `/usr/local/bin/MicroXRCEAgent` | Agent 可执行文件（13K） |
| `/dev/ptp0` | I226 硬件 PHC 时钟设备 |
| `/etc/profile.d/99-proxy.sh` 等 | 代理/环境全局脚本 |

---

## 5. 隐藏目录 / 缓存（一般不用管）

家目录另有约 33 个以 `.` 开头的目录，绝大多数是编辑器、AI 工具与系统缓存，**与无人机链路无关**：

| 目录 | 大小 | 说明 |
|---|---|---|
| `.vscode-server/` | 4.9G | VS Code 远程服务端 |
| `.trae-server/`、`.trae/` | 3.3G / 3.0M | Trae 编辑器 |
| `.local/` | 1.1G | 用户本地程序数据 |
| `.npm-global/`、`.npm/` | 964M / 538M | Node 包缓存 |
| `.var/`、`.gemini/`、`.openclaw/`、`.claude/`、`.copilot/`、`.ai_completion/` | 306M~108K | 各类 AI/工具数据 |
| `.cache/` | 52M | 系统缓存（含 mesa shader cache 上百个子目录，**遍历时最容易被淹没**） |
| `.ros/log/` | 26M | ROS2 客户端日志（不是主管脚本日志） |
| `.config/systemd/user/` | — | 仅 `openclaw-gateway.service` |
| `.ssh/`、`.gnupg/`、`.pki/` | — | 凭据类，勿外传 |

磁盘：`/dev/nvme0n1p1` 172G，已用 110G（67%），可用 55G。占用大头就是上述隐藏缓存，清理前请确认。

---

## 6. 易混淆点与陷阱（重点）

1. **两套 FAST-LIO**：实际跑的是 `~/drone_ws/src/01_slam/fastlio2/`；`~/fastlio_upstream/src/FAST_LIO/` 只是上游对照。主管脚本里同时列了 4 份 `mid360s.yaml`（两个 `src/` + 两个 `install/` 副本）。**改源码 yaml 后必须 `colcon build`，否则运行时读的 `install/.../config/mid360s.yaml` 不变。**
2. **桌面副本已清理 + 按钮现在是整链控制**：`~/Desktop/无人机链路控制/` 下的 8 个脚本副本（含 11-24 的旧 `slam_pipeline.sh`）已于 2026-12-04 归档，现只剩 6 个 `.desktop` 按钮；`Exec` 全部指向 `~/slam_autostart/desktop_ctl.sh`。**2026-12-04 起 `link_ctl.sh` 已升级为硬件 PTP 整链控制器**，这 6 个按钮不再只管 `slam-pipeline` 一个服务，而是按依赖顺序操作整链 5 服务；`Wants=` 不会级联 stop，所以关闭整链必须显式停 PTP 主钟层。改造前备份在 `~/backup_ptp_oneclick_20261204/`。
3. **运行日志不在 `~/log/`**：`~/log/` 是 colcon 残留（带 `COLCON_IGNORE`）；真实运行日志在 `~/slam_autostart/logs/`，共 131 个文件、118 份 `pipeline_*.log`。
4. **`snapshot/` vs `snapshots/`**：前者放脚本，后者放输出，只差一个 s；归类后都在 `~/运维工具/` 下。
5. **静态 IP 别改错文件**：当前生效的是 `Wired connection 1.nmconnection`（`interface-name=enP1p1s0`、`address1=192.168.1.5/24`、`autoconnect=yes`）。`livox-mid360s.nmconnection` 是历史遗留，`interface-name` 写成 `enP8p1s0` 且 `autoconnect=false`，**未生效**。当前网口实际为：`enP1p1s0 = 192.168.1.5/24`（雷达 / 硬件 PTP），`enP8p1s0 = 172.8.35.30/24`（管理口 / SSH，由 `onboard-dhcp` 分配）。
6. **`px4_msgs_b405d755_ws/chain/README.md` 是旧台架文档**：里面写「复用 enP8p1s0 软件 PTP」，与现在 `enP1p1s0` 硬件 PTP 方案不一致，别照抄它的 PTP 步骤。
7. **`~/slam_autostart/slam-pipeline.service` 是副本**：真正生效的是 `/etc/systemd/system/slam-pipeline.service`，改完需 `sudo systemctl daemon-reload`。
8. **设备墙钟与开发机不一致**：`ntp-once` 开机对时一次后冻结时钟，可能出现文件 mtime 与当前墙钟失序。按时间找日志请用 `journalctl -u slam-pipeline -b`，不要用 `ls -t` 跨机比较。
9. **隐藏缓存占了 10G+**：`.vscode-server/` 4.9G、`.trae-server/` 3.3G，`find ~ -maxdepth 3` 会被 `.cache/mesa_shader_cache` 的上百个子目录淹没，检索时务必 `-not -path "*/.*"`。
10. **备份文件不要误推**：项目根目录历史 `.bak_20261203_1651` 等，推送前别用 `git add -A`（`slam_autostart/` 下现只剩 1 个 `.bak_*` 回滚基线）。
11. **清理归档可还原**：2026-12-04 按确认范围把 18 个移动单元（22 个文件/链接）移到 `~/cleanup_archive_20261204/`，**未用 `rm`**。`MANIFEST.md` 记录每个原路径与 md5，`bash ~/cleanup_archive_20261204/restore.sh` 可一键还原（原路径已存在时自动跳过）。归档目录请先保留，确认 7~30 天无影响后再决定是否真删。
12. **★ 目录归类的绝对路径铁律**：2026-12-04 归类时，**8 个运行链路目录被 systemd/脚本/`install/setup.bash` 用 `/home/jetson/...` 绝对路径写死，绝不能移动**（移动即断开机自启，也不能用 symlink 代替——colcon `setup.bash` 靠 `BASH_SOURCE` 真实前缀拼包路径）。同理 `cleanup_archive_20261204/` 与 `backup_ptp_oneclick_20261204/` 的 `restore.sh` 写死自身路径，留原位。**踩过的坑**：`hardware_hal_demo/` 被 `/usr/local/bin/` 下 7 个软链（`dht`/`oled`/`rgb`/`servo`/`music`/`dht_oled`/`seewhat`）用绝对路径指向，初版规划误判为可移动、执行后软链断裂，已还原到原位。教训：归类前不仅要 grep 脚本/服务，还要查 `/usr/local/bin` 软链、Python `.pth`/`.egg-link`、`.desktop`、`crontab`、进程 cwd。完整见 `docs/Nano目录归类规划_20261204.md`。
13. **★ 三套 restore 别混用**：`~/cleanup_archive_20261204/restore.sh`（清旧脚本）、`~/backup_ptp_oneclick_20261204/restore.sh`（一键启停改造）、`~/目录整理_20261204/restore.sh`（目录归类）各自独立、各自写死自己的路径与清单，**互不通用**。

---

## 7. 常用检索命令（可直接复制）

```bash
# 只看非隐藏目录树（避开缓存）
find ~ -maxdepth 2 -type d -not -path "*/.*" | sort

# 找某个配置文件在哪（例：mid360s.yaml）
find ~ -maxdepth 6 -name "mid360s.yaml" -not -path "*/.*" 2>/dev/null

# 找哪些脚本引用了某个路径
grep -rn "fastlio_upstream" ~/slam_autostart/*.sh

# 最新运行日志（按设备本地时间）
ls -lt ~/slam_autostart/logs/ | head

# 本次开机的服务时间线（不受墙钟回退影响）
journalctl -u slam-pipeline -b --no-pager | grep -E "Started|自检结果|FATAL|READY"

# 当前生效的网络连接
nmcli -t -f NAME,DEVICE,AUTOCONNECT con show

# 目录占用排序
du -sh ~/*/ 2>/dev/null | sort -hr | head -20
```

---

## 8. 本次扫描范围与未覆盖部分

- **已逐个读取内容**：33 个非隐藏一级目录的直接条目；`slam_autostart/` 全树；4 个 ROS 工作区的 2~4 级结构与关键源码/配置；`drone_ws/src` 各包顶层；系统侧 `/etc/linuxptp`、`/etc/systemd/system`（相关单元）、`/etc/modules-load.d`、`/etc/NetworkManager/system-connections`、`/usr/local/sbin`、`/usr/local/bin`、`/opt/ros`、`/dev/ptp*`。
- **只给概览未逐文件列举**：`build/`、`install/`、`log/` 内的编译产物（`drone_ws` 15327 个文件、`px4_msgs_b405d755_ws` 13682 个文件），以及隐藏缓存目录（按大小归类）。这是「文件夹级」索引，不是全量文件清单。
- **未读取内容**：`.ssh/` 等凭据类目录、其他账号/系统目录、`/root`、`/opt/nvidia` 内部。
- 扫描阶段只读；之后按用户确认做了归档清理（`mv`，未用 `rm`），设备新增 `~/cleanup_archive_20261204/`。运行脚本、回滚基线、开机自检依赖、6 个桌面按钮、服务状态均未改变，清理后复核 `assert_boot_ready.sh` **15/15 PASS**、`STATE=READY`、`/Odometry 10.000 Hz`。

> 相关背景文档：`docs/45`（I226 网卡接入）、`docs/46`（硬件 PTP 时间戳对齐）、`docs/47`（FAST-LIO 局部重试策略改造）、`docs/硬件PTP时间戳对齐_部署与验收.md`。
