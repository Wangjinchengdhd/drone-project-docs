#!/usr/bin/env bash
# =============================================================================
# desktop_ctl.sh - wrapper for the Nano desktop .desktop launchers.
# Runs link_ctl.sh and keeps the terminal window open so the operator can
# read the result before it closes.
# Usage: bash /home/jetson/slam_autostart/desktop_ctl.sh {start|stop|restart|status|enable|disable|verify}
# =============================================================================
ACTION=${1:-status}
bash /home/jetson/slam_autostart/link_ctl.sh "$ACTION"
rc=$?
echo
echo "=========================================================="
if (( rc == 0 )); then
  echo " [OK] action=$ACTION finished"
else
  echo " [FAILED] action=$ACTION rc=$rc"
fi
echo " Tip: EKF EV fusion stays OFF (EKF2_EV_CTRL=0). Bench only."
echo "=========================================================="
echo
read -r -p "Press Enter to close (按回车关闭窗口)... " _
exit "$rc"
