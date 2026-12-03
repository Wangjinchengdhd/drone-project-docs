#!/usr/bin/env bash
# =============================================================================
# link_ctl.sh - remote controller for the Nano desktop one-click launchers
# Usage: bash /home/jetson/slam_autostart/link_ctl.sh {start|stop|restart|enable|disable|status|verify}
#
# start/stop/restart/enable/disable need root; granted via
# /etc/sudoers.d/slam-pipeline (NOPASSWD, exact systemctl commands only),
# so double-clicking a desktop icon needs no password at all.
#
# 2026-11-23: start/restart now WAIT until the pipeline really reports READY
# (instead of showing the stale STOPPED status from the previous run).
# =============================================================================
UNIT=slam-pipeline.service
BASE=/home/jetson/slam_autostart
STATUS=$BASE/run/status.txt
ACTION=${1:-status}

echo "=========================================================="
echo " Drone link control | $(date '+%F %T') | action=$ACTION"
echo "=========================================================="

wait_ready() {
  local old=$1 i=0 st
  echo
  echo " Waiting for pipeline READY (about 45-70s: Livox + FAST-LIO + self-check + bridge) ..."
  while (( i < 150 )); do
    st=$(grep -E '^(STATE|STARTED)=' "$STATUS" 2>/dev/null | tr '\n' ' ')
    if [[ "$st" == *"STATE=FAILED"* ]]; then
      echo " [ERROR] pipeline reported FAILED; check: journalctl -u $UNIT -n 50"
      return 1
    fi
    if [[ "$st" == *"STATE=READY"* ]]; then
      if [[ -z "$old" ]] || [[ "$st" != *"STARTED=$old"* ]]; then
        echo " [OK] pipeline is READY"
        return 0
      fi
    fi
    sleep 3
    i=$((i+3))
  done
  echo " [WARN] READY not reached in 150s; use 查看链路状态 to check"
  return 0
}

OLD_STARTED=$(grep -oE '^STARTED=[0-9_]+' "$STATUS" 2>/dev/null | cut -d= -f2)
WAS_ACTIVE=$(systemctl is-active "$UNIT" 2>/dev/null)

case "$ACTION" in
  start)
    if [[ "$WAS_ACTIVE" == "active" ]]; then
      echo "[OK] link is already running (no action needed)"
    else
      sudo -n systemctl start "$UNIT" || { echo "[ERROR] systemctl start failed"; exit 1; }
      echo "[OK] systemctl start $UNIT"
      wait_ready "$OLD_STARTED" || exit 1
    fi
    ;;
  restart)
    sudo -n systemctl restart "$UNIT" || { echo "[ERROR] systemctl restart failed"; exit 1; }
    echo "[OK] systemctl restart $UNIT"
    wait_ready "$OLD_STARTED" || exit 1
    ;;
  stop)
    sudo -n systemctl stop "$UNIT" || { echo "[ERROR] systemctl stop failed"; exit 1; }
    echo "[OK] systemctl stop $UNIT"
    sleep 3
    ;;
  enable|disable)
    sudo -n systemctl "$ACTION" "$UNIT" || { echo "[ERROR] systemctl $ACTION failed"; exit 1; }
    echo "[OK] systemctl $ACTION $UNIT"
    sleep 1
    ;;
  status)
    ;;
  verify)
    echo "Running timestamp alignment self-check (report only, no config write) ..."
    nice -n 10 bash "$BASE/slam_boot_verify.sh"
    exit $?
    ;;
  *)
    echo "Usage: link_ctl.sh {start|stop|restart|enable|disable|status|verify}"
    exit 2
    ;;
esac

act=$(systemctl is-active "$UNIT" 2>/dev/null)
[[ "$ACTION" == "stop" && "$act" == "failed" ]] && act="inactive (stopped)"

echo
echo "--- service ---"
echo "enabled : $(systemctl is-enabled "$UNIT" 2>/dev/null)"
echo "active  : $act"
echo "restarts: $(systemctl show "$UNIT" -p NRestarts --no-pager 2>/dev/null | cut -d= -f2)"
echo
echo "--- pipeline status ---"
cat "$STATUS" 2>/dev/null || echo "(no status file)"
echo
echo "--- last boot self-check ---"
cat "$BASE/logs/last_verify.txt" 2>/dev/null || echo "(none)"
echo
echo "--- bridge (last 2 COUNTS) ---"
grep -oE "COUNTS.*" "$BASE/logs/bridge.log" 2>/dev/null | tail -2 || echo "(none)"
echo
echo "--- processes ---"
ps -eo pid,etime,cmd | grep -Ei 'livox_ros_driver2_node|fastlio_mapping|MicroXRCEAgent|odom_bridge' \
  | grep -v grep | cut -c1-120 | head -8
echo "=========================================================="
echo "NOTE: EKF EV fusion stays OFF (EKF2_EV_CTRL=0). Bench mode only."
