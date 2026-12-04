#!/usr/bin/env bash
# =============================================================================
# link_ctl.sh —— 硬件 PTP 整链一键控制器 (Nano 桌面 .desktop 按钮后端)
# 用法: bash /home/jetson/slam_autostart/link_ctl.sh {start|stop|restart|enable|disable|status|verify}
#       DRY_RUN=1 bash ... restart   # 只打印编排, 不执行任何 systemctl 写操作
#
# 2026-12-04: 从「仅 slam-pipeline.service」扩展为硬件 PTP 时间戳对齐整链:
#   jetson-clocks / ntp-once / ptp4l-gm / phc2sys-gm / slam-pipeline (5 服务)
#
# 服务分两类:
#   PERSIST = oneshot 持久前提 (jetson-clocks, ntp-once)
#     - 开机已固化 enabled; 运行期绝不 stop / restart。
#     - ntp-once 若被重新 start 会再次 NTP 对时 -> 墙钟阶跃 ->
#       FAST-LIO position_jump (见 docs/46)。故仅在异常 inactive 时补起。
#     - jetson-clocks 锁频 stop 也不会恢复频率, 停它无意义。
#   RUNTIME = 整链运行期服务 (ptp4l-gm, phc2sys-gm, slam-pipeline)
#     - start 正序: ptp4l-gm -> phc2sys-gm -> slam-pipeline (依赖顺序)
#     - stop  逆序: slam-pipeline -> phc2sys-gm -> ptp4l-gm (先停消费者)
#     - systemd 的 Wants= 只在 start 时级联, stop 不反向停止,
#       所以「关闭整链」必须显式逐个 stop, 否则 PTP 主钟层会空转。
#
# enable / disable: 覆盖全部 5 个服务 (整链开机自启语义)。
#   disable 后 assert_boot_ready.sh 的「5 服务 enabled」项会 FAIL, 属预期。
#
# 提权: /etc/sudoers.d/slam-pipeline (NOPASSWD, 精确命令, 无通配符)。
#   每条 sudo 只带【一个单元】, 才能逐字匹配白名单 (多单元参数无法匹配)。
#   查询类命令 (is-active / is-enabled / show / journalctl / ps) 不需要 root。
#
# 事实边界: bench 模式, EKF2_EV_CTRL=0 未解锁, 未实飞。
# =============================================================================
set -uo pipefail

BASE=/home/jetson/slam_autostart
STATUS=$BASE/run/status.txt
SYSC=/usr/bin/systemctl

PERSIST=(jetson-clocks.service ntp-once.service)
RUNTIME_START=(ptp4l-gm.service phc2sys-gm.service slam-pipeline.service)
RUNTIME_STOP=(slam-pipeline.service phc2sys-gm.service ptp4l-gm.service)
ALL=(jetson-clocks.service ntp-once.service ptp4l-gm.service phc2sys-gm.service slam-pipeline.service)

ACTION=${1:-status}
DRY=${DRY_RUN:-0}
WAIT_MAX=${WAIT_MAX:-240}

OLD_STARTED=$(grep -oE '^STARTED=[0-9_]+' "$STATUS" 2>/dev/null | cut -d= -f2)

# 免密提权封装: 一次一个单元, 精确匹配 sudoers 白名单
sc() {
  local verb=$1 unit=$2
  if [[ "$DRY" == "1" ]]; then
    printf '  [DRY] sudo -n %s %s %s\n' "$SYSC" "$verb" "$unit"
    return 0
  fi
  sudo -n "$SYSC" "$verb" "$unit"
}

active() { "$SYSC" is-active "$1" 2>/dev/null || true; }

wait_ready() {
  local old=$1 i=0 st
  echo
  echo " 等待整链 READY (上限 ${WAIT_MAX}s: PTP 主钟重新收敛 + 雷达重新入域 + Livox + FAST-LIO + 自检 + bridge) ..."
  while (( i < WAIT_MAX )); do
    st=$(grep -E '^(STATE|STARTED)=' "$STATUS" 2>/dev/null | tr '\n' ' ')
    if [[ "$st" == *"STATE=FAILED"* ]]; then
      echo " [ERROR] 主链路报告 FAILED; 查: journalctl -u slam-pipeline -n 50"
      return 1
    fi
    if [[ "$st" == *"STATE=READY"* ]]; then
      if [[ -z "$old" ]] || [[ "$st" != *"STARTED=$old"* ]]; then
        echo " [OK] 整链 READY"
        return 0
      fi
    fi
    sleep 3
    i=$((i+3))
  done
  echo " [WARN] ${WAIT_MAX}s 内未 READY; 用「查看链路状态」复核 (链路可能仍在收敛)"
  return 0
}

do_start() {
  local u st
  echo "--- [1/2] 持久前提 oneshot (active 则不触碰, 仅异常补起) ---"
  for u in "${PERSIST[@]}"; do
    st=$(active "$u")
    if [[ "$st" == "active" ]]; then
      echo "  [keep]  $u (active)"
    else
      echo "  [start] $u (inactive=$st, 补起)"
      sc start "$u" || { echo "  [ERROR] start $u 失败"; return 1; }
    fi
  done
  echo "--- [2/2] 按依赖正序启动运行期整链 ---"
  for u in "${RUNTIME_START[@]}"; do
    echo "  [start] $u"
    sc start "$u" || { echo "  [ERROR] start $u 失败"; return 1; }
    # 给 GM 选举 / PHC 起来一点时间; DRY 模式不实际等待
    if [[ "$u" == "ptp4l-gm.service" && "$DRY" != "1" ]]; then sleep 3; fi
  done
  return 0
}

do_stop() {
  local u
  echo "--- 逆序停止运行期整链 (Wants 不级联 stop, 必须显式逐个停) ---"
  for u in "${RUNTIME_STOP[@]}"; do
    echo "  [stop]  $u"
    sc stop "$u" || echo "  [WARN] stop $u 返回非零 (可能已停止)"
  done
  echo "  [keep]  jetson-clocks / ntp-once 持久前提保持不动"
  [[ "$DRY" != "1" ]] && sleep 2
  return 0
}

show_status() {
  local u
  echo
  echo "--- 硬件 PTP 整链 5 服务 ---"
  printf "  %-26s %-10s %-12s %s\n" UNIT ENABLED ACTIVE NRESTARTS
  for u in "${ALL[@]}"; do
    printf "  %-26s %-10s %-12s %s\n" "$u" \
      "$("$SYSC" is-enabled "$u" 2>/dev/null)" \
      "$(active "$u")" \
      "$("$SYSC" show "$u" -p NRestarts --value 2>/dev/null)"
  done

  echo
  echo "--- PTP 主钟 / PHC 驯服 (journalctl, 只读) ---"
  # 只匹配稳定选主结论, 不匹配 "MASTER to FAULTY" 这类 BMC 瞬态(会误读成故障)
  journalctl -u ptp4l-gm --no-pager -n 400 2>/dev/null \
    | grep -iE 'assuming the grand master role|selected local clock .* as best master' \
    | tail -2 || echo "  (无 GM 记录)"
  journalctl -u phc2sys-gm --no-pager -n 300 2>/dev/null \
    | grep -iE 'offset|s2' | tail -3 || echo "  (无 offset 记录)"

  echo
  echo "--- 主链路状态 ---"
  cat "$STATUS" 2>/dev/null || echo "  (无 status.txt)"
  echo
  echo "--- 最后一次开机自检 ---"
  cat "$BASE/logs/last_verify.txt" 2>/dev/null || echo "  (尚无)"
  echo
  echo "--- bridge 推流计数 (末 2 条) ---"
  grep -oE "COUNTS.*" "$BASE/logs/bridge.log" 2>/dev/null | tail -2 || echo "  (无)"
  echo
  echo "--- 关键进程 ---"
  ps -eo pid,etime,cmd | grep -Ei 'livox_ros_driver2_node|fastlio_mapping|MicroXRCEAgent|odom_bridge' \
    | grep -v grep | cut -c1-120 | head -8
  echo
  echo "--- 固化完整性断言 (关闭开机自启后「服务 enabled」项预期 FAIL) ---"
  bash "$BASE/assert_boot_ready.sh" 2>/dev/null | grep -E 'PASS=|>>>' | tail -3
  echo "=========================================================="
  echo " bench 模式 | EKF EV 融合 OFF (EKF2_EV_CTRL=0) | 未实飞"
  echo "=========================================================="
}

echo "=========================================================="
echo " 硬件 PTP 整链控制 | $(date '+%F %T') | action=$ACTION"
echo " 服务: ${ALL[*]}"
[[ "$DRY" == "1" ]] && echo " *** DRY_RUN: 只打印编排, 不执行任何 systemctl 写操作 ***"
echo "=========================================================="

case "$ACTION" in
  start)
    if [[ "$DRY" != "1" ]] && [[ "$(active slam-pipeline.service)" == "active" ]]; then
      echo "[OK] 整链已在运行 (主链路 active); 如需完整重建请用「重启」"
    else
      do_start || exit 1
      [[ "$DRY" != "1" ]] && { wait_ready "$OLD_STARTED" || exit 1; }
    fi
    ;;
  stop)
    do_stop
    ;;
  restart)
    do_stop
    do_start || exit 1
    [[ "$DRY" != "1" ]] && { wait_ready "$OLD_STARTED" || exit 1; }
    ;;
  enable|disable)
    echo "--- $ACTION 全部 5 个服务 (整链开机自启语义) ---"
    for u in "${ALL[@]}"; do
      echo "  [$ACTION] $u"
      sc "$ACTION" "$u" || echo "  [WARN] $ACTION $u 返回非零"
    done
    if [[ "$ACTION" == "disable" && "$DRY" != "1" ]]; then
      echo "  NOTE: 关闭开机自启后 assert_boot_ready.sh 的「5 服务 enabled」项会 FAIL, 属预期。"
    fi
    ;;
  status)
    ;;
  verify)
    echo "运行时间戳对齐自检 (只报告, 不改配置) ..."
    nice -n 10 bash "$BASE/slam_boot_verify.sh"
    exit $?
    ;;
  *)
    echo "用法: link_ctl.sh {start|stop|restart|enable|disable|status|verify}"
    echo "     DRY_RUN=1 bash link_ctl.sh restart   # 只打印编排, 不实际执行"
    exit 2
    ;;
esac

show_status
