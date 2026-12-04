# 方案二 patch 审阅说明（2026-12-04）

> **状态：仅供审阅，尚未部署。** 设备端 `~/slam_autostart/slam_pipeline.sh` 与本地
> `slam_pipeline_stable.sh` 均未改动，仍是稳定基线。本轮不重启服务、不改 systemd 单元。

## 一、交付物

| 文件 | 用途 |
|---|---|
| `fastlio_retry_20261204.patch` | unified diff，`git apply -p1` / `patch -p1` 可直接应用；7 个 hunk，+152 / -11 行 |
| `slam_pipeline_fastlio_retry_PROPOSAL.sh` | 改后完整脚本（814 行），可直接 `cp` 到设备端部署，不需二次编辑 |
| `fastlio_retry_20261204_审阅说明.md` | 本文件 |

## 二、基线一致性（已实测）

| 项 | 值 |
|---|---|
| 本地 `slam_pipeline_stable.sh` md5 | `2a9c79fff234f2012c089020c9c79647` |
| 设备端 `~/slam_autostart/slam_pipeline.sh` md5 | `2a9c79fff234f2012c089020c9c79647`（一致） |
| 设备端 systemd | `Restart=on-failure` / `RestartSec=20` / `StartLimitBurst=6` per 600s / `KillMode=control-group` |
| 设备端当前 | `active`、`STATE=READY`、`ODOM_HZ=10.000` |

patch 基于设备上真正在跑的版本，不是本地臆测副本。

## 三、改动清单（按 patch hunk 顺序）

| Hunk | 位置 | 改动 |
|---|---|---|
| 1 | 头部第 5 条 | 补一句：启动期频率不达标优先走局部重试 |
| 2 | 头部第 7/8 条 | 注明 12-03 提速实验已回滚；新增第 8 条完整记录方案二背景、铁律、回退方式 |
| 3 | 参数区 | 新增 9 个 `FASTLIO_*` 参数（详见下表） |
| 4 | `wait_topic()` | **修已知假阳性**：旧判据 `head -c 64 \| grep -q .` 把 CLI 单行告警误判为「出数据」；改为滤掉告警行后要求至少一行 YAML `字段名:` 且非空行 ≥ 2；保留 `head -c 4096` 截断避免大消息占内存 |
| 5 | `start_lidar_stable()` 之后 | 新增 3 个函数：`stop_fastlio_only()`、`wait_pointcloud_stable()`、`start_fastlio_with_retry()` |
| 6 | `start_pipeline()` 2/4 步 | `FASTLIO_STRATEGY` 分支：`legacy` 走原路径；默认 `retry` 调 `start_fastlio_with_retry`，全失败才 `die` |
| 7 | `post_check()` | `retry` 模式把频率三连测收窄为「单次记录 + 告警，不 die」；`legacy` 模式**完整保留原频率三连测 + die** |

### 三个新函数要点

- `stop_fastlio_only()`：精确白名单只杀 `ros2 run fast_lio fastlio_mapping` / `.../fastlio_mapping` 两类 cmdline（沿用 `is_pipeline_proc` 口径），显式排除脚本自身、父进程、`bash -c`/`sshd`/`grep`/`systemctl` 等运维命令；删 `run/fastlio.pid`；按 `-mmin +1` 清理死 fastrtps 段（与 `stop_all` 同源，不误删活动段）。**不动 livox / agent / bridge。**
- `wait_pointcloud_stable()`：`Publisher count >= 1` + 连续 `FASTLIO_STABLE_FRAMES` 次 `LIDAR_AGE_MS` 有效（非 NA/空）且 ≤ `MAX_INPUT_AGE_MS` 判「点云流持续」。**不用 `topic hz`**（CustomMsg 大消息 CLI 欠采样）。Livox 侧真断流时此函数先失败，直接交回整链重建，不会误放行。
- `start_fastlio_with_retry()`：每轮 = 局部停 → 点云流确认 → `spawn fastlio` → 等 `/Odometry` 首帧 → 预热 → `topic_hz` 测频。达标即返回；否则 WARN 进入下一轮。3 轮全失败返回 1，由 `start_pipeline()` `die` 交回 systemd。

## 四、新增参数（全部环境变量可覆盖，不重部署即可调）

| 参数 | 默认 | 说明 |
|---|---|---|
| `FASTLIO_STRATEGY` | `retry` | `retry` = 新策略；`legacy` = 完整回退基线 |
| `FASTLIO_RETRY_MAX` | 3 | 局部重试轮数上限 |
| `FASTLIO_RETRY_GAP_SEC` | 2 | 局部停 TERM/KILL 之间的间隔 |
| `FASTLIO_FIRST_FRAME_SEC` | 20 | `/Odometry` 首帧等待上限（方案未列，见下） |
| `FASTLIO_WARMUP_SEC` | 4 | spawn 后预热 |
| `FASTLIO_PROBE_SEC` | 8 | 单次 `topic_hz` 测频时长 |
| `FASTLIO_STABLE_FRAMES` | 3 | 点云流连续确认帧数 |
| `FASTLIO_STABLE_GAP_SEC` | 1 | 点云流确认轮间隔 |
| `FASTLIO_PC_MAX_ROUNDS` | 6 | 点云流确认最多探测轮数（方案未列，见下） |

## 五、相对上一轮方案的两点补强（请重点审阅）

1. **`legacy` 是完整回归，不只是 2/4 步分支。** 若只给 `start_pipeline()` 加分支而把 `post_check()` 一律改窄，则 `legacy` 无法复现原基线行为，灰度对比会失真。因此 `post_check()` 同样按 `FASTLIO_STRATEGY` 分支：`legacy` 保留原「频率三连测不达标即 die」，`retry` 才收窄。
2. **补了 3 个方案未列但必需的参数**：`FASTLIO_FIRST_FRAME_SEC`（避免沿用 `WAIT_TOPIC_SEC=90` 导致 90s×3 的失控等待）、`FASTLIO_WARMUP_SEC`、`FASTLIO_PC_MAX_ROUNDS`。

### 自审时修正的一处缺陷

初版 `wait_pointcloud_stable()` 用「名义秒数」（`while i < 24`）做上限，但每轮 `check_lidar_age.py` 内部最长阻塞 6 秒，实际 24 轮会跑约 168 秒 —— 等待被放大十几倍。已改为**按轮数**循环（`FASTLIO_PC_MAX_ROUNDS=6`），健康时约 7 秒、最坏约 48 秒。`wait_topic()` 也保留 `head -c 4096` 截断，避免把整帧 CustomMsg（数百 KB）读进 shell 变量。

## 六、最坏耗时（如实重估，比方案里的 140s 略高）

上一轮方案估算「最坏约 140s」未计入 age 探针的 6s 阻塞与首帧 20s 上限，重新核算：

| 情形 | 估算 |
|---|---|
| 首次即达标（典型） | 冷启动基线约 95s + 2/4 步净增约 15s ≈ **110s** |
| 退化后重试 2 轮再达标 | ≈ **150s** |
| 3 轮全失败交回 systemd | ≈ **250s**（+ RestartSec 20s + 整链重建），仍优于 12-04 实测 425s |

对照 12-04 实测：两轮 FATAL → `NRestarts=2` → 总耗时 **425s**。本方案消除重复 Livox 收敛（每轮 30–45s）与 20s 冷却，**预期 `NRestarts=0`、总耗时降到 110–150s**。

**边界不变：仍无法保证 ≤60s。** 冷启动单轮含 Livox 收敛 30–45s + 自检 8s，方案二只消除「重复重建」，不压缩任何等待。要进 60s 仍需雷达常电（热启动 62s）。

## 七、明确不改（安全边界）

- 所有门限：`MAX_INPUT_AGE_MS=800`、`MIN_ODOM_HZ=8`、`MAX_AGE_MS=250`、`offset=0`、`EKF2_EV_CTRL=0`、bench 模式。
- `wait_ptp()` 门控、Livox 启动顺序、自检录包 8s + 硬超时、agent/bridge 顺序、systemd 单元、飞控参数。
- **不压缩任何现有等待**（12-03 提速实验已证明压缩等待会破坏 FAST-LIO 必要稳定窗口，是失败根因）。
- 不部署 `slam_pipeline_fast_EXPERIMENTAL_DO_NOT_USE.sh`。
- 时序约束：改动严格限制在 `start_pipeline()` 的 2/4 步内，此时 bridge 尚未启动，`/Odometry` 短暂不发布不会造成 `latched=True` 永久静默。

## 八、静态校验结果

| 项 | 结果 |
|---|---|
| `bash -n` 基线 / proposal | PASS / PASS |
| `git apply --check`（仓库根） | PASS（patch 可干净应用） |
| `patch --dry-run -p1` | PASS |
| 换行符 | 两文件均为 LF，无 CRLF 混入 |
| 残留旧参数 `FASTLIO_PC_WAIT_SEC` | 0 处 |

## 九、审阅通过后的执行步骤（本轮未做）

1. **备份**：设备端 `cp ~/slam_autostart/slam_pipeline.sh ~/slam_autostart/slam_pipeline.sh.bak_before_fastlio_retry_20261204`；本地 baseline 同理另存。
2. **部署**：把 proposal 脚本 `cp` 为设备端 `~/slam_autostart/slam_pipeline.sh`（保持 `chmod +x`），或把 patch 应用到 `slam_pipeline_stable.sh` 后再推送。
3. **灰度**：先 `FASTLIO_STRATEGY=legacy` 重启一次，确认与原基线一致；再切默认 `retry`。
4. **验收**：整机断电冷启动 ≥3 次，每次记录 启动→READY 墙钟耗时、`NRestarts`（目标 0）、自检 `RESULT=PASS`、`/Odometry` ≈10Hz、age、`bridge.log` 无 `latched=True`。3/3 成功且耗时稳定 <120s 视为通过。
5. **回退**：`FASTLIO_STRATEGY=legacy` 环境变量即时生效；或 `cp` 备份还原，单条命令完成。

## 十、事实边界

台架验证、bench 模式、`EKF2_EV_CTRL=0` 未解锁、**未实飞**。本改动只涉及启动编排，不改变「时间戳对齐已验证、未做视觉里程计融合、未实飞」这一事实结论。

> 提醒：本轮新增的 3 个文件在项目 `.git` 中为未跟踪状态，且本地索引仍是旧结构（此前 Git Data API 重建远端留下的历史不一致）。推送时请勿直接 `git add -A`，按需单独 add，或先在本机双击 `sync-to-github.bat`。公开仓库仍含设备密码与内网 IP，建议尽快脱敏并轮转凭据。
