#!/usr/bin/env bash
# =============================================================================
# deploy_ptp_oneclick.sh —— 在 Nano 上部署「硬件 PTP 整链一键启停」
# 通过 stdin 在设备端执行，密码作为参数传入（不写入任何文件、不落盘到项目）：
#   ssh jetson@172.8.35.30 'bash -s -- "<sudo_pw>"' < deploy_ptp_oneclick.sh
#
# 前置：/tmp/ptp_link_ctl.new 与 /tmp/ptp_sudoers.new 已由本地上传。
# 特点：纯配置部署，不 start/stop/restart 任何服务，不打断当前 READY 链路。
# 回退：bash ~/backup_ptp_oneclick_20261204/restore.sh
# =============================================================================
set -uo pipefail
PW=${1:-}
BASE=/home/jetson/slam_autostart
DESK=/home/jetson/Desktop/无人机链路控制
BK=/home/jetson/backup_ptp_oneclick_20261204
NEW_LINK=/tmp/ptp_link_ctl.new
NEW_SUDO=/tmp/ptp_sudoers.new
SUDOERS=/etc/sudoers.d/slam-pipeline

srun() { printf '%s\n' "$PW" | sudo -S -p "" "$@"; }
fail() { echo; echo "!!! 部署中止: $*"; echo "!!! 回退: bash $BK/restore.sh"; exit 1; }

echo "=========================================================="
echo " 部署 硬件PTP整链一键启停 | $(date '+%F %T')"
echo "=========================================================="

# ---- [0] 前置检查 -----------------------------------------------------------
echo "=== [0] 前置检查 ==="
[[ -d "$BK" ]] || fail "备份目录缺失 $BK"
[[ -s "$NEW_LINK" ]] || fail "缺 $NEW_LINK (控制器未上传)"
[[ -s "$NEW_SUDO" ]] || fail "缺 $NEW_SUDO (白名单未上传)"
[[ -n "$PW" ]] || fail "未提供 sudo 密码参数"
bash -n "$NEW_LINK" || fail "新控制器 bash -n 失败"
echo "  bash -n 控制器: OK"
echo "  备份 desktop 数: $(ls -1 "$BK/desktop/" | wc -l) (应为 6)"
echo "  部署前 5 服务状态:"
for s in jetson-clocks ntp-once ptp4l-gm phc2sys-gm slam-pipeline; do
  printf "    %-16s %s\n" "$s" "$(systemctl is-active "$s" 2>/dev/null)"
done

# ---- [1] 校验并安装 sudoers（先做，坏配置会立刻破坏所有 sudo） ---------------
echo "=== [1] 校验并安装 sudoers 白名单 ==="
srun visudo -cf "$NEW_SUDO" || fail "新 sudoers 语法校验失败 (未安装)"
echo "  visudo -cf 新文件: OK"
srun install -o root -g root -m 0440 "$NEW_SUDO" "$SUDOERS" || fail "install sudoers 失败"
srun visudo -c >/tmp/ptp_visudo_global.txt 2>&1 || fail "全局 sudoers 校验失败"
tail -2 /tmp/ptp_visudo_global.txt
echo "  已安装 $SUDOERS (0440 root:root)"
echo "  规则数: $(grep -c '^jetson ALL' "$SUDOERS") (应为 21)"
echo "  免密授权抽查 (sudo -n -l):"
sudo -n -l 2>/dev/null | grep -oE '/usr/bin/systemctl (start|stop|restart|enable|disable) [a-z0-9-]+\.service' | sort -u | sed 's/^/    /'

# ---- [2] 原子替换整链控制器 -------------------------------------------------
echo "=== [2] 替换 link_ctl.sh ==="
chmod 755 "$NEW_LINK"
mv -f "$NEW_LINK" "$BASE/link_ctl.sh" || fail "替换 link_ctl.sh 失败"
bash -n "$BASE/link_ctl.sh" || fail "替换后 bash -n 失败"
echo "  OK  md5=$(md5sum "$BASE/link_ctl.sh" | cut -c1-16)  行数=$(wc -l < "$BASE/link_ctl.sh")"

# ---- [3] 重写 6 个桌面按钮（Name/Exec/action 不变，更新 Comment 与 title） ---
echo "=== [3] 重写 6 个 .desktop ==="
cat > "$DESK/查看链路状态.desktop" <<'DESKEOF'
[Desktop Entry]
Version=1.0
Type=Application
Name=查看链路状态
Comment=查看硬件PTP整链5个服务的 enabled/active、GM主钟与PHC驯服、主链路状态、时间戳对齐自检、固化断言与进程
Exec=gnome-terminal --title=PtpStatus -- bash /home/jetson/slam_autostart/desktop_ctl.sh status
Icon=utilities-terminal
Terminal=false
Categories=Utility;
StartupNotify=true
DESKEOF
cat > "$DESK/启动雷达链路.desktop" <<'DESKEOF'
[Desktop Entry]
Version=1.0
Type=Application
Name=启动雷达链路
Comment=按依赖正序启动硬件PTP整链 (ptp4l-gm -> phc2sys-gm -> slam-pipeline) 并等待 READY；bench 模式，EKF 融合保持关闭
Exec=gnome-terminal --title=PtpStart -- bash /home/jetson/slam_autostart/desktop_ctl.sh start
Icon=utilities-terminal
Terminal=false
Categories=Utility;
StartupNotify=true
DESKEOF
cat > "$DESK/关闭雷达链路.desktop" <<'DESKEOF'
[Desktop Entry]
Version=1.0
Type=Application
Name=关闭雷达链路
Comment=逆序停止硬件PTP整链运行期服务 (slam-pipeline -> phc2sys-gm -> ptp4l-gm)；锁频/一次对时持久前提保持不动；不影响开机自启设置
Exec=gnome-terminal --title=PtpStop -- bash /home/jetson/slam_autostart/desktop_ctl.sh stop
Icon=utilities-terminal
Terminal=false
Categories=Utility;
StartupNotify=true
DESKEOF
cat > "$DESK/重启雷达链路.desktop" <<'DESKEOF'
[Desktop Entry]
Version=1.0
Type=Application
Name=重启雷达链路
Comment=重建硬件PTP整链并等待 READY：逆序停运行期服务 -> 正序起 -> 时间戳对齐自检；PTP主钟重启后雷达需重新入域，约 2-4 分钟
Exec=gnome-terminal --title=PtpRestart -- bash /home/jetson/slam_autostart/desktop_ctl.sh restart
Icon=utilities-terminal
Terminal=false
Categories=Utility;
StartupNotify=true
DESKEOF
cat > "$DESK/开启开机自启.desktop" <<'DESKEOF'
[Desktop Entry]
Version=1.0
Type=Application
Name=开启开机自启
Comment=恢复硬件PTP整链 5 个服务开机自动启动 (systemctl enable 全部)；与 assert_boot_ready.sh 的固化判据一致
Exec=gnome-terminal --title=PtpEnable -- bash /home/jetson/slam_autostart/desktop_ctl.sh enable
Icon=utilities-terminal
Terminal=false
Categories=Utility;
StartupNotify=true
DESKEOF
cat > "$DESK/关闭开机自启.desktop" <<'DESKEOF'
[Desktop Entry]
Version=1.0
Type=Application
Name=关闭开机自启
Comment=取消硬件PTP整链 5 个服务开机自动启动 (systemctl disable 全部)；脚本保留、随时可开回来。关闭后固化断言的 enabled 项预期 FAIL
Exec=gnome-terminal --title=PtpDisable -- bash /home/jetson/slam_autostart/desktop_ctl.sh disable
Icon=utilities-terminal
Terminal=false
Categories=Utility;
StartupNotify=true
DESKEOF
chmod 755 "$DESK"/*.desktop
for f in "$DESK"/*.desktop; do
  printf "  %-28s -> %s\n" "$(basename "$f")" "$(grep -oE 'desktop_ctl.sh [a-z]+' "$f")"
done

# ---- [4] 只读验证：status 与 DRY_RUN 编排 -----------------------------------
echo "=== [4] 只读验证 ==="
echo "--- bash link_ctl.sh status (前 22 行) ---"
bash "$BASE/link_ctl.sh" status 2>&1 | head -22
echo
echo "--- DRY_RUN=1 restart (只打印编排, 不执行) ---"
DRY_RUN=1 bash "$BASE/link_ctl.sh" restart 2>&1 | grep -E '^(\-\-\-|  \[DRY\]|  \[keep\]|  \[start\]|  \[stop\])' | head -30
echo
echo "--- DRY_RUN=1 disable ---"
DRY_RUN=1 bash "$BASE/link_ctl.sh" disable 2>&1 | grep -E '\[DRY\]' | head -6

echo
echo "=== [5] 部署后 5 服务状态 (应与部署前一致, 未打断链路) ==="
for s in jetson-clocks ntp-once ptp4l-gm phc2sys-gm slam-pipeline; do
  printf "  %-16s %s  enabled=%s\n" "$s" "$(systemctl is-active "$s" 2>/dev/null)" "$(systemctl is-enabled "$s" 2>/dev/null)"
done
echo
echo "=========================================================="
echo " 部署完成 (未执行任何 start/stop/restart, 链路保持原状)"
echo " 回退: bash $BK/restore.sh"
echo "=========================================================="
