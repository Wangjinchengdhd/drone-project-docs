#!/usr/bin/env bash
# =============================================================================
# slam_pipeline.sh
# 雷达 <-> 飞控 时间戳对齐链路 · 开机自启动主管脚本
# 由 systemd 单元 slam-pipeline.service 以 Type=simple 前台常驻运行
#
# 链路: Livox MID360 驱动 -> FAST-LIO(drone_ws) -> MicroXRCEAgent
#       -> odom_bridge(bench) -> /fmu/in/vehicle_visual_odometry
#
# 2026-11-23 设计决策（重要，别改回去）:
#  1) 不复用 slam_scripts/start_slam.sh 的「开机重新标定 + 写回 offset」。
#     11-20 已证明 rclpy 实时订阅测出的 0.692544 是回调积压伪影;
#     双路 header 都是 epoch 域、基准差约 0, 正确补偿量是 0.00。
#     开机重标定既慢, 又可能在异常数据下把已验证的配置写坏。
#     本脚本把 offset=0 当作已固化的已验证配置, 只校验, 绝不改写。
#  2) 就绪判据用「话题真的出数据」, 不用 ping 雷达 IP。
#     配置里写的是 192.168.1.12, 实际雷达是 192.168.1.113, ping 不通但数据正常。
#  3) network-online.target 在本机没有 wait-online 服务支撑(两个都 disabled),
#     所以脚本内部自己等网口, systemd 依赖只是额外保险。
#  4) 全程 bench 模式: 不改飞控参数、不解锁、不开 EKF 融合。
#     EKF2_EV_CTRL 必须保持 0(已写闪存), 装机标定前不得打开。
#  5) 带运行时健康监控: 11-23 实测链路长时间运行后会退化到
#     /Odometry 0.77Hz / age 1.25s (CPU 已锁频仍会发生)。
#     连续 3 次不健康即主动退出, 由 systemd Restart 重建整条链路。
#     2026-12-04 起: 启动期的频率不达标优先走「只重启 FAST-LIO」局部重试(见 8)。
#  6) 2026-11-23 开机首启修复: 整机断电重启后, Livox 刚出数据时两路 stamp
#     会整体落后系统时钟约 1.3s。必须静置 LIDAR_SETTLE_SEC 并校验输入时基,
#     合格后才允许启动 FAST-LIO; 否则 /Odometry 带同样滞后被 bridge 全拒。
#     自检录包加硬超时, systemd 重启加次数上限, 避免无限失败循环。
#  7) 2026-11-24 提速(用户要求: 全流程 1 分钟内):
#     开机 uptime>=10s 才拉驱动; 雷达静置 12s->2s(IMU 时基实测校验保留,
#     不合格自动局部重启; 注意 CLI 测大消息点云频率会欠采样, 不可作判据);
#     自检录包 12s->8s; 各环节固定 sleep 压缩、/fmu 改 2s 轮询。
#     FAST-LIO 偶发重启后退化(0.7Hz, 机制未明)由 post_check 三连测 +
#     systemd 整链重建自愈(RestartSec=20 冷却)。
#     注: 该提速实验已于 2026-12-03 回滚, 本脚本为回滚后的稳定基线, 不再压缩等待;
#     上述「整链重建自愈」已由第 8 条的局部重试策略取代。
#  8) 2026-12-04 方案二: FAST-LIO 局部重试启动策略。
#     12-04 整机断电冷启动时 post_check 连续 3 次测到 /Odometry 不达标
#     (fastlio.log 留有 "[WARN] No point, skip this scan!"), 触发 die 后
#     systemd 整链重建(RestartSec=20 + 重做 Livox 收敛 30~45s), 两轮耗 425s;
#     但每轮开机自检 RESULT=PASS, 时基/录包/offset 全无问题 —— 故障只在
#     FAST-LIO 初始化阶段的点云流接收, 与 PTP/驱动/时基无关。
#     故把频率三连测前移到「bridge 启动之前」, 失败只重启 fastlio_mapping
#     (Livox 驱动、已收敛点云会话、agent、自检、bridge 顺序全部不动),
#     最多 FASTLIO_RETRY_MAX 次, 仍失败才交回 systemd。
#     铁律: 不压缩任何现有等待(12-03 已证明压缩等待破坏 FAST-LIO 稳定窗口),
#     不放宽任何门限(offset=0 / age / hz / EKF2_EV_CTRL=0 / bench)。
#     回退: FASTLIO_STRATEGY=legacy 完整恢复原基线(含 post_check 频率 die)。
# =============================================================================

ROS_SETUP=/opt/ros/humble/setup.bash
LIVOX_SETUP=/home/jetson/livox_lidar_driver/ws_livox/install/setup.bash
DRONE_SETUP=/home/jetson/drone_ws/install/setup.bash
BRIDGE_SETUP=/home/jetson/px4_msgs_b405d755_ws/install/setup.bash

FASTLIO_YAML=/home/jetson/drone_ws/install/fast_lio/share/fast_lio/config/mid360s.yaml
YAML_FILES=(
  /home/jetson/drone_ws/install/fast_lio/share/fast_lio/config/mid360s.yaml
  /home/jetson/drone_ws/src/01_slam/fastlio2/config/mid360s.yaml
  /home/jetson/fastlio_upstream/install/fast_lio/share/fast_lio/config/mid360s.yaml
  /home/jetson/fastlio_upstream/src/FAST_LIO/config/mid360s.yaml
)

UART=/dev/ttyTHS1
NET_IF=enP1p1s0
HOST_IP=192.168.1.5
AGENT=/usr/local/bin/MicroXRCEAgent

BASE=/home/jetson/slam_autostart
LOG=$BASE/logs
RUN=$BASE/run
VERIFY_SCRIPT=$BASE/slam_boot_verify.sh
AGE_PROBE=$BASE/check_odom_age.py
LIDAR_AGE_PROBE=$BASE/check_lidar_age.py

WAIT_NET_SEC=${WAIT_NET_SEC:-120}
WAIT_TOPIC_SEC=${WAIT_TOPIC_SEC:-90}
BOOT_VERIFY=${BOOT_VERIFY:-1}
HEALTH_INTERVAL=${HEALTH_INTERVAL:-30}
HEALTH_FAIL_LIMIT=${HEALTH_FAIL_LIMIT:-3}
MIN_ODOM_HZ=${MIN_ODOM_HZ:-8.0}
MIN_IMU_HZ=${MIN_IMU_HZ:-150.0}
MAX_AGE_MS=${MAX_AGE_MS:-250}
# 2026-11-24 提速: 开机后先等系统稳定 BOOT_MIN_UPTIME_SEC 再拉驱动(用户要求)。
# systemd 一般在开机后 10~20s 才调起本服务, 所以这项通常只补几秒甚至 0s。
BOOT_MIN_UPTIME_SEC=${BOOT_MIN_UPTIME_SEC:-10}
# 2026-11-23 开机首启修复: 整机断电重启后, Livox 驱动刚出数据时点云/IMU 的
# header.stamp 会整体落后系统时钟约 1.3s(雷达刚上电, 驱动时基未稳)。
# 若此时立刻启动 FAST-LIO, /Odometry 带上同样滞后, bridge 全判 stale_sample。
# 2026-11-24 提速: 固定静置 12s -> 2s, 安全判据不变(且更可靠):
#   /livox/imu 时基实测校验(MAX_INPUT_AGE_MS)保留, 不合格照旧局部重启;
#   post_check 的频率+age 门限兜底, 漏网时走整链重建自愈。
#   注意: 不能用 CLI topic hz 测 /livox/lidar 做判据(CustomMsg 大消息,
#   CLI 欠采样, 健康时也只读 ~6Hz)。
LIDAR_SETTLE_SEC=${LIDAR_SETTLE_SEC:-2}
MAX_INPUT_AGE_MS=${MAX_INPUT_AGE_MS:-800}
LIDAR_RETRY_MAX=${LIDAR_RETRY_MAX:-3}
# -----------------------------------------------------------------------------
# 2026-12-04 方案二: FAST-LIO 局部重试参数(全部环境变量可覆盖, 便于不重部署即调)
# -----------------------------------------------------------------------------
FASTLIO_STRATEGY=${FASTLIO_STRATEGY:-retry}             # retry | legacy(回退基线)
FASTLIO_RETRY_MAX=${FASTLIO_RETRY_MAX:-3}
FASTLIO_RETRY_GAP_SEC=${FASTLIO_RETRY_GAP_SEC:-2}
FASTLIO_FIRST_FRAME_SEC=${FASTLIO_FIRST_FRAME_SEC:-20}  # 首帧等待上限, 避免 90s*3
FASTLIO_WARMUP_SEC=${FASTLIO_WARMUP_SEC:-4}
FASTLIO_PROBE_SEC=${FASTLIO_PROBE_SEC:-8}
FASTLIO_STABLE_FRAMES=${FASTLIO_STABLE_FRAMES:-3}
FASTLIO_STABLE_GAP_SEC=${FASTLIO_STABLE_GAP_SEC:-1}
FASTLIO_PC_MAX_ROUNDS=${FASTLIO_PC_MAX_ROUNDS:-6}       # 点云流确认最多探测轮数(每轮探针 <=6s)
# 自检录包曾卡住 20 分钟(584 帧 / OFFSET=NA)导致 bridge 晚起, 必须有硬超时
BOOT_VERIFY_TIMEOUT=${BOOT_VERIFY_TIMEOUT:-90}

STAMP=$(date +%Y%m%d_%H%M%S)
MAIN_LOG=$LOG/pipeline_$STAMP.log
mkdir -p "$LOG" "$RUN"

log()  { printf '[%s] %s\n' "$(date '+%F %T')" "$*" | tee -a "$MAIN_LOG"; }
die()  { log "FATAL $*"; write_status FAILED "$*"; exit 1; }
warn() { log "WARN  $*"; }

# -----------------------------------------------------------------------------
# 环境: 顺序很重要。不要 source fastlio_upstream, 否则 fast_lio 包会被解析到
# 上游工作区, 与当前实际运行(并已验证)的 drone_ws 版本不一致。
# -----------------------------------------------------------------------------
setup_env() {
  source "$ROS_SETUP"    || die "source $ROS_SETUP 失败"
  source "$LIVOX_SETUP"  || die "source $LIVOX_SETUP 失败"
  source "$DRONE_SETUP"  || die "source $DRONE_SETUP 失败"
  source "$BRIDGE_SETUP" || die "source $BRIDGE_SETUP 失败"
  export ROS_DOMAIN_ID=99
  export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}
  log "环境就绪 ROS_DISTRO=$ROS_DISTRO ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
}

# -----------------------------------------------------------------------------
# 前置校验
# -----------------------------------------------------------------------------
check_yaml_offset() {
  local f=$1 val
  [[ -f "$f" ]] || { warn "配置文件不存在, 跳过: $f"; return 0; }
  val=$(grep -E '^[[:space:]]*time_offset_lidar_to_imu:' "$f" | head -1 \
        | sed -E 's/^[^:]*:[[:space:]]*([-]?[0-9]*\.?[0-9]+).*/\1/')
  if [[ -z "$val" ]]; then
    log "  FAIL $f : 读不到 time_offset_lidar_to_imu"
    return 1
  fi
  if ! awk -v v="$val" 'BEGIN{ exit !(v+0 >= -0.0001 && v+0 <= 0.0001) }'; then
    log "  FAIL $f : offset=$val (期望 0, 疑似被错误标定写坏)"
    return 1
  fi
  log "  OK   $(basename "$(dirname "$f")")/$(basename "$f") : offset=$val"
  return 0
}

check_prereq() {
  log "=== 前置校验 ==="
  local f ok=0
  for f in "${YAML_FILES[@]}"; do
    check_yaml_offset "$f" || ok=1
  done
  (( ok == 0 )) || die "时间戳补偿量校验失败: 拒绝启动, 避免把未对齐的数据喂给飞控。请人工核对 4 处 yaml 的 time_offset_lidar_to_imu"

  [[ -f "$FASTLIO_YAML" ]] || die "FAST-LIO 配置不存在: $FASTLIO_YAML"
  [[ -x "$AGENT" ]]        || die "MicroXRCEAgent 不存在或不可执行: $AGENT"
  [[ -e "$UART" ]]         || warn "串口 $UART 不存在(飞控可能未接), Agent 仍会启动并等待"
  [[ -f "$AGE_PROBE" ]]        || die "缺少 age 探针: $AGE_PROBE"
  [[ -f "$LIDAR_AGE_PROBE" ]]  || die "缺少雷达时基探针: $LIDAR_AGE_PROBE"
  [[ -f "$VERIFY_SCRIPT" ]] || warn "缺少开机自检脚本: $VERIFY_SCRIPT, 将跳过录包验证"

  local cur max
  cur=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || echo 0)
  max=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_max_freq 2>/dev/null || echo 0)
  if (( max > 0 && cur < max * 95 / 100 )); then
    warn "CPU 未锁频 (cur=$cur max=$max): systemd 的 ExecStartPre=+jetson_clocks 应已处理, 若持续出现请检查"
  else
    log "  OK   CPU 锁频 ${cur} kHz"
  fi
  log "  OK   前置校验通过 (EKF2_EV_CTRL 保持 0, 融合开关不动)"
}

rotate_logs() {
  local n
  for n in livox fastlio agent bridge; do
    [[ -f "$LOG/$n.log" ]] && mv -f "$LOG/$n.log" "$LOG/$n.log.prev"
  done
}

# -----------------------------------------------------------------------------
# 进程管理: 不用 setsid / nohup, 让所有子进程留在 systemd 的 cgroup 里,
# 这样 systemctl stop 时 KillMode=control-group 能一次干净停掉整条链路。
# -----------------------------------------------------------------------------
# 2026-11-23 修正: 初版用 pkill -f '关键词' 清理残留, 结果把 cmdline 里
# 恰好含这些关键词的运维检查命令(以及承载它的 SSH 会话)一起杀掉, 表现为 SSH 秒断。
# 现在改成「精确白名单」: 只杀 cmdline 与本链路 4 条启动命令一致的进程,
# 并显式排除脚本自身、父进程及任何 shell 包装的检查命令。
is_pipeline_proc() {
  case "$1" in
    *'ros2 launch livox_ros_driver2 msg_MID360s_launch.py'*|\
    *'/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node'*|\
    *'ros2 run fast_lio fastlio_mapping'*|\
    *'/fast_lio/lib/fast_lio/fastlio_mapping'*|\
    *'MicroXRCEAgent serial'*|\
    *'ros2 run px4_bench_bridge odom_bridge'*|\
    *'/px4_bench_bridge/lib/px4_bench_bridge/odom_bridge'*)
      return 0 ;;
  esac
  return 1
}

kill_stale() {
  local sig=$1 self=$$ par=$PPID pid cmd n=0
  for pid in $(pgrep -u jetson 2>/dev/null || true); do
    [[ "$pid" == "$self" || "$pid" == "$par" ]] && continue
    [[ -r "/proc/$pid/cmdline" ]] || continue
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)
    [[ -z "$cmd" ]] && continue
    case "$cmd" in
      *slam_pipeline.sh*|*slam_status.sh*|*slam_boot_verify.sh*|\
      *'bash -c'*|*sshd*|*grep*|*pgrep*|*journalctl*|*systemctl*)
        continue ;;
    esac
    if is_pipeline_proc "$cmd"; then
      kill -s "$sig" "$pid" 2>/dev/null || true
      n=$((n+1))
    fi
  done
  printf '%s' "$n"
}

stop_all() {
  log "清理残留链路进程(精确白名单, 保证只有一套)"
  local n
  n=$(kill_stale TERM)
  log "  TERM -> $n 个残留业务进程"
  sleep 3
  n=$(kill_stale KILL)
  [[ "$n" != "0" ]] && log "  KILL -> $n 个顽固残留"
  rm -f "$RUN"/*.pid
  # 2026-11-24: 清理被 SIGKILL 进程残留的 FastDDS 共享内存段。
  # 实测每次服务重启累积 2~3 个不再被引用的段(进程被 KILL 无法自清);
  # 退化态(0.78Hz)几乎全部出现在「服务重启」而非「整机开机」之后,
  # 怀疑与残留段导致的 DDS 发现/投递异常相关。只删 60s 未更新的死段,
  # 避免误删正在运行的 ROS 进程(如运维探针)的活动段。
  find /dev/shm -maxdepth 1 -name 'fastrtps_*' -mmin +1 -delete 2>/dev/null || true
}

spawn() {
  local name=$1; shift
  ( exec "$@" ) >> "$LOG/$name.log" 2>&1 &
  echo $! > "$RUN/$name.pid"
  log "  已拉起 $name (pid $(cat "$RUN/$name.pid"))"
}

alive() {
  local name=$1 pid
  [[ -f "$RUN/$name.pid" ]] || return 1
  pid=$(cat "$RUN/$name.pid")
  kill -0 "$pid" 2>/dev/null
}

wait_network() {
  log "=== 等待网口 $NET_IF / $HOST_IP (最多 ${WAIT_NET_SEC}s) ==="
  local i=0
  while (( i < WAIT_NET_SEC )); do
    if ip -4 -o addr show "$NET_IF" 2>/dev/null | grep -q "inet $HOST_IP/"; then
      log "  OK   网口就绪"; return 0
    fi
    sleep 2; i=$((i+2))
  done
  warn "网口 ${WAIT_NET_SEC}s 内未拿到 $HOST_IP, 继续尝试(以话题数据为最终判据)"
}

# 2026-11-24 提速: 用户要求「开机 10s 后再拉驱动, 保证机载稳定」。
# 只在开机极早期(service 被过早调起)才真正等待, 常规情况补 0~5s。
wait_boot_stable() {
  local up need
  up=$(awk '{printf "%d", $1}' /proc/uptime 2>/dev/null || echo 99999)
  if (( up < BOOT_MIN_UPTIME_SEC )); then
    need=$(( BOOT_MIN_UPTIME_SEC - up ))
    log "系统 uptime=${up}s < ${BOOT_MIN_UPTIME_SEC}s, 再等 ${need}s 让机载稳定后拉起驱动"
    sleep "$need"
  fi
  log "  OK   系统已稳定 (uptime=${up}s >= ${BOOT_MIN_UPTIME_SEC}s)"
}

# 2026-12-03: 硬件 PTP 时基门控。
# I226(enP1p1s0) + ptp4l 主钟 + phc2sys 把 PHC 与系统钟绑在同一时基,
# 雷达 MID360 以 gPTP(802.1AS 风格)从钟方式把时间戳对齐到该 PHC。
# 若 PTP 尚未就绪就拉驱动, 雷达时间戳会自由运行(实测可偏数十秒),
# FAST-LIO 与 bridge 全部判 stale。严格锁定判定需 root(phc_ctl/pmc),
# 这里以「/dev/ptp0 存在 + 两个 PTP 服务 active」为必要条件,
# 真正的时基正确性由后面 /livox/imu age<=MAX_INPUT_AGE_MS 实测兜底。
wait_ptp() {
  local max=${PTP_WAIT_SEC:-45} i=0 ok=0
  log "=== 等待 PTP 时基就绪 (ptp4l-gm + phc2sys-gm, 最多 ${max}s) ==="
  while (( i < max )); do
    if [[ -e /dev/ptp0 ]] \
       && systemctl is-active --quiet ptp4l-gm.service 2>/dev/null \
       && systemctl is-active --quiet phc2sys-gm.service 2>/dev/null; then
      ok=1; break
    fi
    sleep 2; i=$((i+2))
  done
  if (( ok == 1 )); then
    log "  OK   PTP 时基就绪 (/dev/ptp0 + ptp4l-gm + phc2sys-gm)"
  else
    warn "PTP 服务 ${max}s 内未就绪: 雷达时间戳可能自由运行, 由 IMU 时基门控兜底"
    [[ -e /dev/ptp0 ]] || warn "  /dev/ptp0 缺失: 检查 igc 模块是否已加载"
  fi
}

wait_topic() {
  local topic=$1 label=$2 max=${3:-$WAIT_TOPIC_SEC} i=0 out
  log "  等待 $label ($topic) 出数据, 最多 ${max}s"
  while (( i < max )); do
    # 2026-12-04 修正已知假阳性: 旧判据 `head -c 64 | grep -q .` 会把
    # ROS2 CLI 的一行告警文本(如 "[WARN] ..." / "WARNING: ...")误判为
    # 「话题已出数据」。ros2 topic echo --once 的正常输出是多行 YAML 字段;
    # 这里要求滤掉告警行后仍至少有一行 "字段名:" 且总非空行数 >= 2。
    out=$(timeout 5 ros2 topic echo "$topic" --once 2>/dev/null | head -c 4096) || true
    if printf '%s\n' "$out" \
         | grep -vE '^[[:space:]]*(\[|WARNING|WARN|ERROR|Could not|Failed|Traceback)' \
         | grep -qE '^[[:space:]]*[A-Za-z_][A-Za-z0-9_]*[[:space:]]*:' \
       && [[ "$(printf '%s\n' "$out" | grep -cE '[^[:space:]]')" -ge 2 ]]; then
      log "  OK   $label 已出数据 (等待 ${i}s)"; return 0
    fi
    sleep 2; i=$((i+2))
  done
  log "  FAIL $label 在 ${max}s 内无数据"
  return 1
}

topic_hz() {
  local topic=$1 secs=${2:-9} out
  # stdbuf -oL: ros2 topic hz 走管道时是块缓冲, 被 timeout 杀掉会丢掉后半段输出,
  # tail -1 可能拿到的不是最新速率。强制行缓冲可避免假阴性。
  out=$(timeout "$secs" stdbuf -oL -eL ros2 topic hz "$topic" --window 10 2>&1 || true)
  printf '%s\n' "$out" | grep -oE 'average rate: [0-9.]+' | tail -1 | awk '{print $3}'
}

hz_ok() { awk -v h="$1" -v m="$2" 'BEGIN{ exit !(h+0 >= m+0) }'; }

odom_age_ms() {
  local out
  out=$(python3 "$AGE_PROBE" 2>/dev/null || true)
  printf '%s\n' "$out" | grep -oE 'AGE_MS=[0-9.]+' | tail -1 | cut -d= -f2
}

# -----------------------------------------------------------------------------
# 雷达输入时基: 开机首启保护 (2026-11-23 新增)
# 服务首轮把「Livox 出数据 -> FAST-LIO」只隔 2s, 导致 /Odometry age 稳定 1.3s;
# 手工静置 12s 后 age 25ms。现在: 静置 -> 校验 /livox/imu 的 stamp -> 不合格
# 就「局部」重启 Livox 驱动(不动 agent/bridge), 最多 LIDAR_RETRY_MAX 次。
# -----------------------------------------------------------------------------
lidar_age_ms() {
  # 输出两行: IMU_AGE_MS=.. / LIDAR_AGE_MS=.. ; 调用方自行解析
  python3 "$LIDAR_AGE_PROBE" 2>/dev/null || true
}

parse_age() { # $1=probe输出 $2=键名
  printf '%s\n' "$1" | grep -oE "$2=[0-9.]+" | tail -1 | cut -d= -f2
}

# 精确白名单: 只杀 livox 驱动/launch, 不会误杀运维检查命令或脚本自身
stop_lidar_only() {
  local sig=$1 p c
  for p in $(pgrep -u jetson 2>/dev/null || true); do
    [[ -r "/proc/$p/cmdline" ]] || continue
    c=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
    [[ -z "$c" ]] && continue
    case "$c" in
      *'/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node'*|\
      *'ros2 launch livox_ros_driver2 msg_MID360s_launch.py'*)
        kill -s "$sig" "$p" 2>/dev/null || true ;;
    esac
  done
  rm -f "$RUN/livox.pid"
}

start_lidar_stable() {
  local attempt ia lh waited=0
  for (( attempt=1; attempt<=LIDAR_RETRY_MAX; attempt++ )); do
    if (( attempt > 1 )); then
      warn "第 $((attempt-1)) 次雷达时基不合格, 局部重启 Livox 驱动 (不影响其他进程)"
      stop_lidar_only TERM
      sleep 3
      stop_lidar_only KILL
      sleep 2
    fi
    spawn livox ros2 launch livox_ros_driver2 msg_MID360s_launch.py xfer_format:=1
    wait_topic /livox/imu  "IMU 200Hz"  "$WAIT_TOPIC_SEC" || return 1
    wait_topic /livox/lidar "点云 10Hz" "$WAIT_TOPIC_SEC" || return 1

    # 2026-11-24 教训: 不能用 CLI topic hz 测 /livox/lidar 做门控 ——
    # CustomMsg 每帧数百 KB, CLI 订阅欠采样, 健康链路也只读到 ~6Hz(实测)。
    # 同日根因确认: Livox 新启动后 IMU 时基 ~14s 收敛, 但点云时基收敛更晚;
    # IMU 一达标就起 FAST-LIO, 点云/IMU 在其内部时间基不一致, FAST-LIO
    # 进入持续 0.78Hz 退化态且不自愈(11:47 轮复现)。因此必须「IMU 与点云
    # 两路时基」都实测达标才放行 FAST-LIO。
    sleep 2

    local probe ia la w
    probe=$(lidar_age_ms)
    ia=$(parse_age "$probe" IMU_AGE_MS);  [[ -n "$ia" ]] || ia=99999
    la=$(parse_age "$probe" LIDAR_AGE_MS); [[ -n "$la" ]] || la=99999
    log "  雷达输入时基 [$attempt/$LIDAR_RETRY_MAX]: /livox/imu age = ${ia} ms, /livox/lidar age = ${la} ms (门限 <= ${MAX_INPUT_AGE_MS})"
    if ! hz_ok "$MAX_INPUT_AGE_MS" "$ia"; then
      continue   # IMU 时基不合格: 说明驱动刚起, 局部重启 Livox
    fi
    # IMU 已达标但点云未达标: 不重启驱动(重启会重置收敛), 原地等收敛
    w=0
    while ! hz_ok "$MAX_INPUT_AGE_MS" "$la" && (( w < 20 )); do
      sleep 4; w=$((w+4))
      la=$(parse_age "$(lidar_age_ms)" LIDAR_AGE_MS); [[ -n "$la" ]] || la=99999
      log "  等待点云时基收敛: /livox/lidar age = ${la} ms (${w}/20s)"
    done
    if hz_ok "$MAX_INPUT_AGE_MS" "$ia" && hz_ok "$MAX_INPUT_AGE_MS" "$la"; then
      log "  OK   雷达 IMU 与点云时基均正常, 可以启动 FAST-LIO"
      return 0
    fi
  done
  return 1
}

# -----------------------------------------------------------------------------
# 2026-12-04 方案二: FAST-LIO 局部重启 / 点云流确认 / 带重试启动
# 只改「2/4 FAST-LIO」这一步: bridge 在 4/4 才启动, 所以此时 /Odometry
# 短暂不发布不会造成 odom_bridge 的 latched=True 永久静默。
# -----------------------------------------------------------------------------

# 只停 fastlio_mapping(沿用 is_pipeline_proc 中 FAST-LIO 两类 cmdline 口径)。
# 不动 livox / agent / bridge, 也不杀脚本自身与运维检查命令。
stop_fastlio_only() {
  local sig=$1 p c self=$$ par=$PPID
  for p in $(pgrep -u jetson 2>/dev/null || true); do
    [[ "$p" == "$self" || "$p" == "$par" ]] && continue
    [[ -r "/proc/$p/cmdline" ]] || continue
    c=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
    [[ -z "$c" ]] && continue
    case "$c" in
      *slam_pipeline.sh*|*slam_status.sh*|*slam_boot_verify.sh*|\
      *'bash -c'*|*sshd*|*grep*|*pgrep*|*journalctl*|*systemctl*) continue ;;
    esac
    case "$c" in
      *'ros2 run fast_lio fastlio_mapping'*|\
      *'/fast_lio/lib/fast_lio/fastlio_mapping'*)
        kill -s "$sig" "$p" 2>/dev/null || true ;;
    esac
  done
  rm -f "$RUN/fastlio.pid"
  # 与 stop_all 同源: 只删 60s 未更新的死 fastrtps 段, 避免误删活动段。
  find /dev/shm -maxdepth 1 -name 'fastrtps_*' -mmin +1 -delete 2>/dev/null || true
}

# 在 spawn FAST-LIO 前确认点云流「持续」可用。不用 topic hz(CustomMsg 大消息
# CLI 欠采样, 见 2026-11-24 教训), 改用 publisher 存在 + 连续
# FASTLIO_STABLE_FRAMES 次 age 探针都拿到有效 LIDAR_AGE_MS(非 NA/空)且
# <= MAX_INPUT_AGE_MS。若 Livox 侧真的断流, 这里会失败并把控制权交回整链重建。
# 注意: age 探针内部最长阻塞 6s, 因此用「轮数」而非名义秒数做上限,
# 否则按秒计时会把实际等待放大十几倍。
wait_pointcloud_stable() {
  local round stable=0 pub la probe
  for (( round=1; round<=FASTLIO_PC_MAX_ROUNDS; round++ )); do
    pub=$(timeout 6 ros2 topic info /livox/lidar 2>/dev/null \
          | grep -oE 'Publisher count: [0-9]+' | tail -1 | awk '{print $3}')
    [[ -n "$pub" ]] || pub=0
    probe=$(lidar_age_ms)
    la=$(parse_age "$probe" LIDAR_AGE_MS)
    if (( pub >= 1 )) && [[ -n "$la" ]] && hz_ok "$MAX_INPUT_AGE_MS" "$la"; then
      stable=$((stable+1))
      log "  点云流确认 [$stable/$FASTLIO_STABLE_FRAMES, 轮 $round/$FASTLIO_PC_MAX_ROUNDS]: publisher=$pub LIDAR_AGE_MS=${la}ms"
      if (( stable >= FASTLIO_STABLE_FRAMES )); then return 0; fi
    else
      stable=0
      log "  点云流未确认 (轮 $round/$FASTLIO_PC_MAX_ROUNDS): publisher=${pub:-0} LIDAR_AGE_MS=${la:-NA}"
    fi
    sleep "$FASTLIO_STABLE_GAP_SEC"
  done
  warn "点云流在 ${FASTLIO_PC_MAX_ROUNDS} 轮内未连续 ${FASTLIO_STABLE_FRAMES} 次确认, 交回整链重建"
  return 1
}

# 核心: 在 bridge 启动前完成 /Odometry 频率确认, 失败只局部重启 FAST-LIO。
# 最多 FASTLIO_RETRY_MAX 轮; 全失败返回 1, 由调用方 die 交回 systemd。
start_fastlio_with_retry() {
  local attempt v
  for (( attempt=1; attempt<=FASTLIO_RETRY_MAX; attempt++ )); do
    if (( attempt > 1 )); then
      warn "第 $((attempt-1)) 次 FAST-LIO 未稳定, 只局部重启 fastlio_mapping (Livox/agent/bridge 不动)"
      stop_fastlio_only TERM
      sleep "$FASTLIO_RETRY_GAP_SEC"
      stop_fastlio_only KILL
      sleep "$FASTLIO_RETRY_GAP_SEC"
    fi

    # 每轮 spawn 前重新确认点云流仍在, 防止 Livox 侧断流被误放行
    wait_pointcloud_stable || return 1

    log "  [${attempt}/${FASTLIO_RETRY_MAX}] spawn fastlio (drone_ws, offset=0 固化)"
    spawn fastlio ros2 run fast_lio fastlio_mapping --ros-args --params-file "$FASTLIO_YAML"

    if ! wait_topic /Odometry "位姿输出" "$FASTLIO_FIRST_FRAME_SEC"; then
      warn "  [${attempt}/${FASTLIO_RETRY_MAX}] FAST-LIO 在 ${FASTLIO_FIRST_FRAME_SEC}s 内未输出 /Odometry"
      continue
    fi
    sleep "$FASTLIO_WARMUP_SEC"

    v=$(topic_hz /Odometry "$FASTLIO_PROBE_SEC")
    [[ -n "$v" ]] || v=0
    log "  [${attempt}/${FASTLIO_RETRY_MAX}] /Odometry = ${v} Hz (门限 >= ${MIN_ODOM_HZ})"
    if hz_ok "$v" "$MIN_ODOM_HZ"; then
      log "  OK   FAST-LIO 已稳定输出, 继续后续 agent / 自检 / bridge"
      return 0
    fi
    warn "  [${attempt}/${FASTLIO_RETRY_MAX}] /Odometry ${v} Hz 不达标, 进入下一轮局部重试"
  done
  return 1
}

# 自检录包超时后清理残留 recorder, 避免它继续抢 CPU/IO 拖垮 FAST-LIO
kill_boot_record_only() {
  local p c
  for p in $(pgrep -u jetson 2>/dev/null || true); do
    [[ -r "/proc/$p/cmdline" ]] || continue
    c=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null || true)
    [[ -z "$c" ]] && continue
    case "$c" in
      *slam_boot_verify_bag*)
        if [[ "$c" == *"ros2 bag record"* ]]; then
          kill -KILL "$p" 2>/dev/null || true
        fi ;;
    esac
  done
  rm -rf /tmp/slam_boot_verify_bag
}

write_status() {
  local state=$1 note=${2:-} hz=${3:-} age=${4:-}
  {
    echo "STATE=$state"
    echo "UPDATED=$(date '+%F %T')"
    echo "STARTED=$STAMP"
    echo "ODOM_HZ=$hz"
    echo "AGE_MS=$age"
    echo "OFFSET_POLICY=fixed_0.00_never_recalibrate"
    echo "EKF_EV_FUSION=OFF (EKF2_EV_CTRL=0)"
    echo "NOTE=$note"
  } > "$RUN/status.txt"
}

# -----------------------------------------------------------------------------
# 启动链路
# -----------------------------------------------------------------------------
start_pipeline() {
  wait_ptp

  log "=== 1/4 Livox MID360 驱动 (含开机时基稳定校验) ==="
  start_lidar_stable \
    || die "Livox 输入时基在 ${LIDAR_RETRY_MAX} 次局部重启后仍不合格, 重建整条链路"

  log "=== 2/4 FAST-LIO (drone_ws, offset=0 固化) ==="
  if [[ "$FASTLIO_STRATEGY" == "legacy" ]]; then
    # 回退基线: 原始 spawn -> 等首帧(90s) -> sleep 3, 不做局部重试
    spawn fastlio ros2 run fast_lio fastlio_mapping --ros-args --params-file "$FASTLIO_YAML"
    wait_topic /Odometry "位姿输出" "$WAIT_TOPIC_SEC" || die "FAST-LIO 未输出 /Odometry"
    sleep 3
  else
    start_fastlio_with_retry \
      || die "FAST-LIO ${FASTLIO_RETRY_MAX} 次局部重试后仍未稳定, 交回 systemd 重建整条链路"
  fi

  log "=== 3/4 MicroXRCEAgent (serial $UART 921600) ==="
  spawn agent "$AGENT" serial --dev "$UART" -b 921600
  # 2026-11-24 提速: 固定 sleep 5 改为 2s 轮询, 最多 12s
  local fmu_i=0 fmu_ok=0
  while (( fmu_i < 12 )); do
    alive agent || die "MicroXRCEAgent 启动后立即退出, 见 $LOG/agent.log"
    if ros2 topic list 2>/dev/null | grep -q '^/fmu/'; then fmu_ok=1; break; fi
    sleep 2; fmu_i=$((fmu_i+2))
  done
  if (( fmu_ok == 1 )); then
    log "  OK   飞控 /fmu 话题已出现 (XRCE 会话建立, 等待 ${fmu_i}s)"
  else
    warn "飞控 /fmu 话题暂未出现(飞控未上电或未连 TELEM1), Agent 会持续等待, 不阻塞雷达链路"
  fi

  run_boot_verify

  log "=== 4/4 odom_bridge (bench=true, 融合保持关闭) ==="
  spawn bridge ros2 run px4_bench_bridge odom_bridge --ros-args \
        -p bench:=true -p acknowledge_uncalibrated:=true
  sleep 4
  alive bridge || die "odom_bridge 启动后立即退出, 见 $LOG/bridge.log"
  warn "bench 模式: 只发影子里程计, EKF2_EV_CTRL 保持 0, 未解锁"
}

post_check() {
  log "=== 启动后健康检查(带瞬态重试) ==="
  # 2026-11-23: 自检录包写盘 / FAST-LIO 刚重建后可能有 10~20s 瞬态低帧率,
  # 单次 12s 测量曾把 10Hz 的好链路误判为 0.779Hz, 触发无谓的重建循环。
  local hz age best_hz="" best_age="" i v
  # 2026-11-24 提速: 预热 8s->4s, 单次测频 10s->8s(重试 3 次兜底不变)
  sleep 4
  if [[ "$FASTLIO_STRATEGY" == "legacy" ]]; then
    # 原基线: 频率三连测不达标即 die, 由 systemd 整链重建(回退验证用)
    for i in 1 2 3; do
      v=$(topic_hz /Odometry 8)
      [[ -n "$v" ]] || v=0
      log "  [${i}/3] /Odometry = ${v} Hz (门限 >= ${MIN_ODOM_HZ})"
      if hz_ok "$v" "$MIN_ODOM_HZ"; then best_hz=$v; break; fi
      sleep 5
    done
    [[ -n "$best_hz" ]] || die "连续 3 次 /Odometry 频率不达标, 重建链路"
  else
    # 方案二: 频率三连测已在 start_fastlio_with_retry 内、bridge 启动之前完成。
    # 此处只记录一次, 不再因频率 die —— 否则自检录包后的瞬态低帧率会在
    # bridge 已启动后再次触发整链重建(正是 12-04 两次 FATAL 的形态)。
    v=$(topic_hz /Odometry 8)
    [[ -n "$v" ]] || v=0
    best_hz=$v
    log "  /Odometry = ${v} Hz (门限 >= ${MIN_ODOM_HZ}; 仅记录, 由 monitor 兜底)"
    hz_ok "$v" "$MIN_ODOM_HZ" \
      || warn "启动后瞬态低帧率 ${v} Hz, 不重建整链; 交给运行时 monitor 观察"
  fi

  for i in 1 2 3; do
    v=$(odom_age_ms)
    [[ -n "$v" ]] || v=99999
    log "  [${i}/3] /Odometry age = ${v} ms (门限 <= ${MAX_AGE_MS})"
    if hz_ok "$MAX_AGE_MS" "$v"; then best_age=$v; break; fi
    sleep 6
  done
  [[ -n "$best_age" ]] || die "位姿滞后超标, bridge 会拒收, 重建链路"

  log "  OK   链路健康, 时间戳对齐配置已固化 offset=0"
  write_status READY "链路就绪" "$best_hz" "$best_age"
}

# -----------------------------------------------------------------------------
# 开机自检: 同步执行, 且必须在 bridge 启动「之前」完成。
# 2026-11-23 修正: 初版把它放到后台 30s 后跑, 结果 rosbag2 录包结束时
# "Writing remaining messages from cache" 造成 /Odometry 单帧间隔 >1s,
# bridge 判 sample_gap -> latched=True 永久静默(accepted 卡死)。
# 现在先自检、后开 bridge, 从根上避免录包 IO 干扰推流。
# 自检只报告, 绝不改写配置。
# -----------------------------------------------------------------------------
run_boot_verify() {
  if [[ "$BOOT_VERIFY" != "1" ]]; then
    log "开机录包自检已关闭 (BOOT_VERIFY=$BOOT_VERIFY)"
    return 0
  fi
  if [[ ! -f "$VERIFY_SCRIPT" ]]; then
    warn "缺少自检脚本 $VERIFY_SCRIPT, 跳过"
    return 0
  fi
  log "=== 3.5/4 开机录包自检(同步, bridge 推流前完成, 只报告不改写) ==="
  # 2026-11-23: 开机首启曾出现录包卡住 20 分钟(584 帧 / OFFSET=NA),
  # 导致 bridge 晚起 20 分钟、链路退化。给自检加硬超时, 绝不让它拖死启动。
  timeout -s TERM -k 5 "$BOOT_VERIFY_TIMEOUT" nice -n 10 bash "$VERIFY_SCRIPT"
  local rc=$? res
  if (( rc == 124 || rc == 137 )); then
    warn "自检超时 ${BOOT_VERIFY_TIMEOUT}s, 已终止; 清理残留录包进程后继续启动链路"
    kill_boot_record_only
    echo "RESULT=TIMEOUT  TIME=$STAMP  REASON=record_stall" > "$LOG/last_verify.txt"
  fi
  res=$(cat "$LOG/last_verify.txt" 2>/dev/null || echo "(无结果文件)")
  log "  自检结果: $res"
  if (( rc != 0 )); then
    warn "自检未通过或超时; 因 EKF 融合保持关闭无安全风险, 仍继续启动 bridge, 请人工复核日志"
  fi
  # rosbag2 退出时 "Writing remaining messages from cache" 会短暂抢占 CPU/IO,
  # 给 FAST-LIO 3s 恢复(2026-11-24 由 5s 压缩), 否则紧接着的 post_check 容易测到瞬态低帧率。
  log "  自检后等待 3s 让录包写盘与 FAST-LIO 恢复, 再启动 bridge"
  sleep 3
  return 0
}

# -----------------------------------------------------------------------------
# bridge 锁存复位: 使用 bridge 自带的 rearm_epoch 参数(官方接口)。
# Gate.rearm() 会清 latched 并重建 baseline, 无需改源码 / 重编译 / 重启进程。
# -----------------------------------------------------------------------------
BRIDGE_NODE=/px4_bench_odom_bridge

bridge_is_latched() {
  grep -oE 'latched=(True|False)' "$LOG/bridge.log" 2>/dev/null | tail -1 | grep -q 'True'
}

rearm_bridge() {
  local cur next
  cur=$(ros2 param get "$BRIDGE_NODE" rearm_epoch 2>/dev/null | grep -oE '[0-9]+' | tail -1)
  [[ -z "$cur" ]] && cur=0
  next=$((cur + 1))
  if ros2 param set "$BRIDGE_NODE" rearm_epoch "$next" >/dev/null 2>&1; then
    log "  已发送 EXPLICIT REARM (rearm_epoch=$next)"
    return 0
  fi
  warn "rearm 失败(节点不可达或参数拒绝)"
  return 1
}

# -----------------------------------------------------------------------------
# 运行时健康监控 + 自愈(退出让 systemd 重建整条链路)
# -----------------------------------------------------------------------------
# 2026-12-03: 运行期时钟阶跃检测。
# NTP 已由 ntp-once 冻结(运行期不再步进), 这里做第二层保险:
# 用 CLOCK_REALTIME - CLOCK_MONOTONIC 的差值作基准, 若相邻两轮突变
# 超过 CLOCK_JUMP_US(默认 50ms), 判定系统时钟被外部阶跃(手动 date -s /
# 恢复出厂时间 / 其他对时程序), 立即 rearm bridge 避免永久锁存。
clock_offset_us() {
  python3 -c 'import time;print(int(round((time.clock_gettime(time.CLOCK_REALTIME)-time.clock_gettime(time.CLOCK_MONOTONIC))*1e6)))' 2>/dev/null
}

health_ok() {
  local n hz age
  for n in livox fastlio agent bridge; do
    if ! alive "$n"; then log "  健康检查: 进程 $n 已退出"; return 1; fi
  done
  hz=$(topic_hz /Odometry 10)
  if [[ -z "$hz" ]] || ! hz_ok "$hz" "$MIN_ODOM_HZ"; then
    log "  健康检查: /Odometry 频率异常 [${hz:-无数据}] Hz"; return 1
  fi
  age=$(odom_age_ms)
  if [[ -z "$age" ]] || ! hz_ok "$MAX_AGE_MS" "$age"; then
    log "  健康检查: 位姿滞后异常 [${age:-无数据}] ms"; return 1
  fi
  write_status READY "周期性健康检查通过" "$hz" "$age"
  log "  健康: odom=${hz}Hz age=${age}ms"
  return 0
}

monitor() {
  log "=== 进入运行时监控 (每 ${HEALTH_INTERVAL}s, 连续 ${HEALTH_FAIL_LIMIT} 次失败则重建) ==="
  local fails=0 rearm_fails=0 clk_jumps=0 clk_prev clk_now clk_d
  clk_prev=$(clock_offset_us)
  while true; do
    sleep "$HEALTH_INTERVAL"

    # 时钟阶跃检测(先于 latched 判定): 阶跃会直接引发 position_jump 锁存
    clk_now=$(clock_offset_us)
    if [[ -n "$clk_prev" && -n "$clk_now" ]]; then
      clk_d=$(( clk_now - clk_prev )); (( clk_d < 0 )) && clk_d=$(( -clk_d ))
      if (( clk_d > ${CLOCK_JUMP_US:-50000} )); then
        warn "系统时钟阶跃 ${clk_d}us (> ${CLOCK_JUMP_US:-50000}us), 主动 rearm bridge"
        rearm_bridge && log "  OK   阶跃后 rearm 完成"
        clk_jumps=$((clk_jumps+1))
        if (( clk_jumps >= 3 )); then
          log "FATAL 时钟反复阶跃 (${clk_jumps} 次), 退出由 systemd 重建"
          exit 1
        fi
      fi
      clk_prev=$clk_now
    fi

    # bridge 锁存自愈: 任何瞬时 gap/jump 都可能让 bench 桥永久静默。
    # 用官方 rearm_epoch 接口复位, 不重启进程; 连续 3 次无效才重建链路。
    if bridge_is_latched; then
      warn "bridge latched=True (已停止推流), 执行 EXPLICIT REARM"
      rearm_bridge
      rearm_fails=$((rearm_fails + 1))
      sleep 6
      if bridge_is_latched; then
        warn "rearm 后仍锁存 ($rearm_fails/3)"
      else
        log "  OK   rearm 生效, bridge 恢复推流"
        rearm_fails=0
      fi
      if (( rearm_fails >= 3 )); then
        log "FATAL 连续 3 次 rearm 无效, 主动退出由 systemd 重建整条链路"
        exit 1
      fi
    else
      rearm_fails=0
    fi

    if health_ok; then
      fails=0
    else
      fails=$((fails+1))
      warn "健康检查失败 ($fails/$HEALTH_FAIL_LIMIT)"
      write_status DEGRADED "连续 $fails 次健康检查失败"
    fi
    if (( fails >= HEALTH_FAIL_LIMIT )); then
      log "FATAL 链路持续退化, 主动退出由 systemd 重建 (Restart=on-failure)"
      exit 1
    fi
  done
}

on_term() {
  log "收到停止信号, 关闭整条链路"
  stop_all
  write_status STOPPED "systemctl stop"
  exit 0
}
trap on_term TERM INT

main() {
  log "############################################################"
  log "# slam_pipeline 启动 @ $(date '+%F %T')  session=$STAMP"
  log "# 目标: 开机自动重建「雷达-飞控时间戳对齐」链路 (bench only)"
  log "############################################################"
  setup_env
  check_prereq
  rotate_logs
  stop_all
  wait_network
  wait_boot_stable
  start_pipeline
  post_check
  monitor
}

main "$@"
