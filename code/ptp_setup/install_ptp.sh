#!/bin/bash
# =============================================================================
# install_ptp.sh —— 在 Jetson Orin (JetPack 6 / L4T 36.4.3) 上从零部署
#                   Intel I226 硬件 PTP 主钟，供 Livox MID360 对齐时间戳
# 2026-12-03 实测固化版。设计目标：幂等（可反复运行），失败即停并打印原因。
# 用法：sudo bash install_ptp.sh
# 详见 docs/硬件PTP时间戳对齐_部署与验收.md
# =============================================================================
set -euo pipefail

NIC="${NIC:-enP1p1s0}"          # I226-V PCIe 网卡接口名（注意不是 enp1s0）
PHC="${PHC:-/dev/ptp0}"
CONF_SRC="$(cd "$(dirname "$0")" && pwd)"

log() { echo "[install_ptp] $*"; }

# ---- 0. 必须 root ----
if [[ $EUID -ne 0 ]]; then
  echo "请以 root 运行：sudo bash $0" >&2
  exit 1
fi

# ---- 1. 前置检查：网卡存在 + igc 驱动已加载 + PHC 设备存在 ----
log "检查网卡 $NIC ..."
ip link show "$NIC" >/dev/null 2>&1 || { echo "网卡 $NIC 不存在，请先确认接口名（ip -br link）" >&2; exit 1; }

log "检查 igc 驱动 ..."
if ! lsmod | grep -q '^igc'; then
  echo "igc 模块未加载。I226 (8086:125c) 需要额外编译的 igc 驱动：" >&2
  echo "  - 源码：~/igc_build（来自 gregkh/linux v5.15.148，需补 igc_xdp.c/h）" >&2
  echo "  - 编译：make M=\$PWD CONFIG_IGC=m" >&2
  echo "  - 安装：模块放到 /lib/modules/\$(uname -r)/extra/igc.ko，depmod -a" >&2
  echo "  - 开机自加载：/etc/modules-load.d/igc.conf 写入 'igc'" >&2
  exit 1
fi

log "检查 PHC 设备 $PHC ..."
[[ -e "$PHC" ]] || { echo "$PHC 不存在——igc 驱动未正确绑定网卡" >&2; exit 1; }
log "硬件时间戳能力："
ethtool -T "$NIC" 2>/dev/null | grep -E 'SO_TIMESTAMPING|hardware' || true

# ---- 2. 安装配置与 systemd 单元 ----
log "安装 ptp4l 配置 -> /etc/linuxptp/ptp4l-gm.conf"
install -m 644 "$CONF_SRC/ptp4l-gm.conf" /etc/linuxptp/ptp4l-gm.conf

log "安装 systemd 单元"
install -m 644 "$CONF_SRC/ptp4l-gm.service"   /etc/systemd/system/ptp4l-gm.service
install -m 644 "$CONF_SRC/phc2sys-gm.service" /etc/systemd/system/phc2sys-gm.service

# ---- 3. 使能并启动 ----
log "daemon-reload + enable + restart"
systemctl daemon-reload
systemctl enable ptp4l-gm.service phc2sys-gm.service
systemctl restart ptp4l-gm.service
sleep 3
systemctl restart phc2sys-gm.service

# ---- 4. 快速自检 ----
log "服务状态："
systemctl is-active ptp4l-gm.service phc2sys-gm.service
log "GM 角色（应看到 assuming the grand master role）："
journalctl -u ptp4l-gm --no-pager -n 30 2>/dev/null | grep -i 'grand master' | tail -2 || true
log "PHC vs 系统钟偏差（应 < 1us）："
phc_ctl "$NIC" cmp 2>&1 | tail -1 || true

log "完成。运行 verify_ptp.sh 做端到端验收。"
