# 硬件 PTP 时间戳对齐 —— 部署与验收（2026-12-03 实测固化版）

> **本文定位**：把已在本机（Jetson Orin，主机名 203）跑通并冷重启验证的硬件 PTP 方案固化为可复现的部署与验收手册。所有参数、配置、服务文件均来自设备实测原文，配套脚本在 `code/ptp_setup/`。
>
> **与旧文档的关系（重要订正）**：`docs/时间戳对齐完整分析.md`（写于 2026-11-20）的结论是"PTP 救不了、硬件网卡用不上"。该结论在当时的软件时间戳条件下成立，但 **2026-12-03 已用 Intel I226 硬件 PHC + gPTP 从钟方式打通**，旧结论随之作废。以本文为准。两者不矛盾：旧文解决的是"两路时间戳同源、不依赖绝对时间"的标定问题；本文解决的是"让雷达时钟硬件级锁定到统一时基"的问题。

---

## 1. 一句话结论

用 I226-V 网卡的硬件 PHC 做 PTP 主钟（Grandmaster），MID360 以 802.1AS/gPTP 风格从钟同步，把雷达时间戳硬件级锁定到系统时基。实测 PHC 偏差 **-52 ns**、开机自检 **RESULT=PASS**、`/Odometry` 稳定 10 Hz。

## 2. 硬件与软件环境

| 项 | 值 |
|---|---|
| 平台 | Jetson Orin，JetPack 6 / L4T 36.4.3 / Ubuntu 22.04 / 内核 5.15.148-tegra，8 GB |
| 网卡 | Intel I226-V（PCIe 8086:125c），接口名 **`enP1p1s0`**（不是 `enp1s0`） |
| PHC | `/dev/ptp0`，`ethtool -T` 具备 hardware-transmit / receive / raw-clock |
| 雷达 | Livox MID360，实际 IP `192.168.1.113`，MAC 前缀 `34:91:f0` |
| 管理口 | `enP8p1s0` = `172.8.35.30`（SSH：jetson@172.8.35.30） |
| 数据口 | `enP1p1s0` = `192.168.1.5`（与 MID360_config.json 的 host_net_info 一致） |

## 3. 落地链路（理解方向）

```
系统钟 CLOCK_REALTIME  ←phc2sys -O 0→  I226 PHC (/dev/ptp0)
        ↑ NTP 开机对时一次后冻结(timesyncd 停用，运行期无阶跃)
        │
        └─ PTP 主钟 ptp4l (GM, P2P, transportSpecific 0x1) ──gPTP──> MID360 从钟
                                                              雷达点云/IMU 时间戳锁定到同一 PHC
```

关键点：系统钟是整条时基链的上游，所以必须先冻结 NTP 运行期步进（否则一次 6.4 分钟的阶跃会让 bridge 反复判 position_jump 并锁存）；再用 phc2sys 把系统钟与 PHC 绑在一起；最后 ptp4l 把 PHC 作为 GM 播给雷达。

## 4. 参数铁律（改动会直接导致失败）

| 参数 | 值 | 为什么不能改 |
|---|---|---|
| `delay_mechanism` | `P2P` | MID360 是 802.1AS/gPTP 风格，用对等延迟机制 |
| `transportSpecific` | `0x1` | gPTP 标志，缺失雷达不识别 |
| `ptp_dst_mac` / `p2p_dst_mac` | `01:80:C2:00:00:0E` | 默认 `01:1B:19:00:00:00` 时雷达收不到 Sync，表现为只有 Pdelay 没有锁定 |
| `time_stamping` | `hardware` | 软件时间戳精度不够 |
| `phc2sys -O` | `0` | 不带 `-O`/`-w` 会 exit 255；GM 模式下 `-w` 会永久 Waiting for ptp4l。曾误加 `-O -37`（怀疑 TAI-UTC），实测推翻并回退 |
| `clockClass` / `priority1` | `6` / `128` | 确保本地钟被选为 best master、assume GM 角色 |

> **历史教训**：中途误判雷达时钟比系统钟差 37 s（TAI-UTC）并加 `-O -37`，实测推翻——雷达时钟就等于 PHC，那 37 s 只是雷达未锁定时自由运行的值。已回退 `-O 0`。

## 5. 部署步骤（从零复现）

### 5.1 编译并安装 igc 驱动（仅新机器需要）

系统内核缺 I226 的 igc 模块：

```bash
# 源码来自 gregkh/linux v5.15.148 的 drivers/net/ethernet/intel/igc
cd ~/igc_build
# 注意：该目录 Makefile 的 obj-$(CONFIG_IGC) 默认空构建，需手动改为 obj-m += igc.o
# 且需补充 igc_xdp.c / igc_xdp.h
make -C /lib/modules/$(uname -r)/build M=$PWD CONFIG_IGC=m
sudo make -C /lib/modules/$(uname -r)/build M=$PWD CONFIG_IGC=m modules_install
sudo depmod -a
echo igc | sudo tee /etc/modules-load.d/igc.conf
sudo modprobe igc
```

### 5.2 固化静态 IP（避免重启后 IP 抢占导致 SSH 失联）

```bash
# enP1p1s0 用 nmcli profile "Wired connection 1" 固化 192.168.1.5/24
sudo nmcli connection modify "Wired connection 1" \
  ipv4.method manual ipv4.addresses 192.168.1.5/24 connection.autoconnect yes
```

### 5.3 一键部署 PTP 配置与服务

```bash
cd code/ptp_setup
sudo bash install_ptp.sh      # 幂等，安装 ptp4l-gm.conf + 两个 service 并 enable
```

脚本会检查网卡、igc 模块、PHC 设备，然后安装 `ptp4l-gm.conf`、`ptp4l-gm.service`、`phc2sys-gm.service` 并启动。

### 5.4 配套服务（缺一不可）

| 服务 | 作用 | 关键点 |
|---|---|---|
| `ptp4l-gm.service` | PTP 主钟 | `-i enP1p1s0 -f /etc/linuxptp/ptp4l-gm.conf` |
| `phc2sys-gm.service` | 系统钟同步到 PHC | `-s CLOCK_REALTIME -c /dev/ptp0 -m -O 0` |
| `ntp-once.service` | 开机对时一次后冻结 | 调 `ntp_once.sh`，最后 `systemctl stop systemd-timesyncd` |
| `jetson-clocks.service` | CPU 锁频 | 不锁频 FAST-LIO 掉到 0.8 Hz、位姿滞后 1.3 s |
| `slam-pipeline.service` | 整链编排 | 含 PTP 门控 `wait_ptp()`，PTP 未就绪不拉驱动 |

四份服务文件原文见 `code/ptp_setup/`（`ptp4l-gm.service`、`phc2sys-gm.service`），`ntp-once.sh`、`jetson-clocks.service` 逻辑见第 3、6 节说明。

### 5.5 雷达端设置（唯一无法由软件完成的步骤）

MID360 需在其配套上位机 **Livox Viewer 2** 中把 Time Sync 切到 **PTP** 模式。SDK2 头文件无 PTP 配置接口，只能由上位机设置一次（设置会存入雷达）。判定是否成功见第 6 节第 4 项抓包。

## 6. 验收（一键脚本 + 手工判据）

```bash
cd code/ptp_setup
bash verify_ptp.sh            # 抓包部分自动 sudo 提权
```

脚本逐项验收 5 类指标，全部 PASS 才算链路成立：

1. **服务状态**：`ptp4l-gm` / `phc2sys-gm` / `slam-pipeline` / `jetson-clocks` / `ntp-once` 均 active；`systemd-timesyncd` 必须 inactive。
2. **GM 角色**：`journalctl -u ptp4l-gm` 出现 `assuming the grand master role`。
3. **PHC 偏差**：`sudo phc_ctl enP1p1s0 cmp` 的 `offset from CLOCK_REALTIME` < 1 µs（实测 **-52 ns**）。
4. **雷达加入域**：`sudo tcpdump -i enP1p1s0 'ether proto 0x88f7 or ether host 01:80:c2:00:00:0e'` 能抓到 clock id `0x3491f0...`（MAC 34:91:f0）发出的 `peer delay req`。这是 12-03 遗留待办的最终判据，已确认达成。
5. **开机自检**：`journalctl -u slam-pipeline` 中 `RESULT=PASS ... OFFSET=0.00 MED=20.0 ZERO=0/66`；时基 age：IMU ≈ 0.6 ms、点云 ≈ 267 ms（门限 800 ms）。

## 7. 实测数据速查（2026-12-03）

| 指标 | 值 |
|---|---|
| PHC vs 系统钟 | **-52 ns** |
| 自检结果 | `RESULT=PASS OFFSET=0.00 MED=20.0 ZERO=0/66` |
| IMU 时基 age | 0.6 ms |
| 点云时基 age | 267.5 ms（帧级延迟，稳定，远低于 800 ms 门限） |
| Sync 频率 | 8 Hz（logSyncInterval -3） |
| PTP 角色 | local clock `000acd.fffe.0b002d` 为 best master，port 1 GM |
| `/Odometry` 频率 | 10.004 Hz（ROS_DOMAIN_ID=99） |
| 冷重启 | 16:11 开机全自动拉起，约 10 min 无异常 |

## 8. 排障经验（踩过的坑）

| 现象 | 根因 | 解法 |
|---|---|---|
| 雷达只有 Pdelay 不锁定 | `ptp_dst_mac`/`p2p_dst_mac` 用了默认值 | 改为 `01:80:C2:00:00:0E` |
| phc2sys exit 255 | 未指定 `-O`/`-w` | 加 `-O 0` |
| phc2sys 永久等待 | GM 模式下用了 `-w` | 改用 `-O 0` |
| bridge 反复 position_jump 锁存 | timesyncd 步进 6.4 分钟 | ntp-once 开机对时后停用 timesyncd |
| FAST-LIO 掉到 0.8 Hz、位姿滞后 1.3 s | CPU 动态调频 | jetson-clocks 锁频 1.728 GHz |
| 雷达时间戳自由运行偏几十秒 | PTP 未就绪就拉驱动 | slam_pipeline 的 `wait_ptp()` 门控 + IMU age 实测兜底 |
| 本机 ros2 看不到话题 | ROS_DOMAIN_ID 默认 0 | `export ROS_DOMAIN_ID=99`（管道用域 99） |
| 误加 `-O -37` | 误判 TAI-UTC 37 s | 实测推翻，回退 `-O 0` |

## 9. 文件清单

```
code/ptp_setup/
├── ptp4l-gm.conf          # 主钟配置（关键参数固化）
├── ptp4l-gm.service       # ptp4l systemd 单元
├── phc2sys-gm.service     # phc2sys systemd 单元
├── install_ptp.sh         # 从零部署脚本（幂等）
├── verify_ptp.sh          # 端到端验收脚本（5 项）
├── assert_boot_ready.sh   # 开机自启完整性断言（6 类 15 项，只读）
├── slam_pipeline_stable.sh                         # ★ Nano 端当前运行的稳定版主管道（665 行）
└── slam_pipeline_fast_EXPERIMENTAL_DO_NOT_USE.sh  # ✗ 提速实验版：未通过验证，禁止部署
```

`assert_boot_ready.sh` 部署到 Nano 端 `~/slam_autostart/assert_boot_ready.sh`，用于确认"固化状态本身"是否齐全（igc 自加载、静态 IP、5 服务 enabled、NTP 冻结、CPU 锁频、最近自检 PASS），冷重启前后各跑一次即可验证开机自启链路完整。

## 10. 启动耗时验证与「≤60s」结论（2026-12-03 整机断电实测）

### 结论先行

| 场景 | 稳定版实测 | 判定 |
|---|---|---|
| 服务重启 / 热启动（雷达常电、点云会话保持） | **62 秒**（16:17:01 → 16:18:03，一次成功） | 接近 ≤60s |
| 整机断电冷启动（雷达同步断电） | 约 **85–90 秒**，且第一轮常因 FAST-LIO 退化需 systemd 重建 | 无法稳定 ≤60s |

**「一分钟内」在整机冷启动场景无法可靠达成，提速实验版已回滚。** Nano 端当前运行 `slam_pipeline_stable.sh`（即提速改造前的稳定基线）。

### 提速实验为何失败

以 87 秒基线做耗时分解后，压缩了全部固定等待与采样窗口（清理残留 3→1s、静置 2→1s、收敛轮询 4→1s、自检录包 8→6s、探针超时 6→1.2s、健康检查预热 4→2s、测频 8→5s 等），脚本流程一度压到 **28 秒**。但连续多轮真机验证均失败：

| 轮次 | 现象 | 结果 |
|---|---|---|
| 整机断电第一轮 | 首检点云 `age=288ms`「单帧假达标」即放行 FAST-LIO | `No point, skip this scan!` → 0.781Hz / 0Hz，FATAL |
| 重建轮 | 首检 `3022ms` 超标 → 被迫等收敛到 `266.7ms` | 一次成功，9.996Hz |
| 加「连续 3 次稳定确认」后 | 3/3 达标仍退化；自检后 age 419→1245ms | FATAL 位姿滞后 |
| 恢复预热/静置后 | 仍 0.781Hz 退化 | FATAL 频率不达标 |

FAST-LIO 日志反复出现 `[WARN] No point, skip this scan!`，说明**退化根因是 FAST-LIO 初始化时点云流未被稳定接收，与「时基 age 是否达标」无关**。压缩启动等待改变了 FAST-LIO 的启动时机，破坏了原基线里看似冗余、实为必要的稳定窗口。继续调 sleep 属于在错误方向上叠加改动。

### 已回滚

设备上三份脚本已回滚到 `*.bak_fast_20261203_2021` 基线（录包 8s、探针 6s、静置 2s、预热 4s、测频 8s、原始门控逻辑）。回滚后服务重启验证：**一次成功 READY**、自检 `RESULT=PASS OFFSET=0.00 ZERO=0/74`、`/Odometry=9.994Hz`、`age=64.4ms`、无重建。

### 若要真正达成 ≤60s（工程建议）

1. **让雷达常电、不随 Nano 断电**：整机断电是耗时主因（雷达点云会话重建 + FAST-LIO 重新初始化）。雷达预热后仅重启 Nano，稳定版 62 秒；再从不触碰 FAST-LIO 的后置等待里省 2–4 秒即可达标。
2. **改 FAST-LIO 启动策略**而非压缩等待：例如在点云流持续确认后单独重启 FAST-LIO 节点（不动 Livox 驱动），或给 FAST-LIO 增加初始化重试。需单独验证，不能靠调 sleep 替代。
3. 不要启用 `slam_pipeline_fast_EXPERIMENTAL_DO_NOT_USE.sh`。

### 已知独立缺陷（诊断用）

`wait_topic()` 用 `ros2 topic echo --once | grep -q .` 判「出数据」，无 publisher 时会把 CLI 告警文本误判为成功；`check_lidar_age.py` 收不到点云帧时返回 `LIDAR_AGE_MS=NA`，管道兜底为 `99999 ms`。因此日志里「点云 10Hz 已出数据 OK」不代表点云持续可用，最终以 `ros2 topic info /livox/lidar` 的 `Publisher count` 与 `sudo tcpdump -i enP1p1s0 -nn 'udp port 56301'` 的大包为准。

## 11. 遗留事项（不属于 PTP，但影响实飞）

- 飞控 PX6C 已通过 `/dev/ttyTHS1` 联通，`/fmu` 话题 69 个在线；PX4↔Nano DDS timesync 偏差约 1.3ms，飞控—Nano—雷达三方时间戳同处 epoch 域。
- bridge 仍为 bench 模式，`EKF2_EV_CTRL=0` 未解锁；真融合需先做外参/杆臂标定、录 ULog 标定 `EKF2_EV_DELAY`，再开启融合。
- 未实飞。以上三项属于「验证层级与推进路线」的后续阶段，与硬件 PTP 对齐本身无关。
