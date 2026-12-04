#!/bin/bash
# =============================================================================
# verify_ptp.sh —— 端到端验收：确认硬件 PTP 时间戳链路真的成立
# 用法：bash verify_ptp.sh         （抓包部分需要 sudo，会按需提权）
# 2026-12-03 实测固化版。验收 5 项，任何一项失败都会明确标出。
# 详见 docs/硬件PTP时间戳对齐_部署与验收.md
# =============================================================================
set -uo pipefail

NIC="${NIC:-enP1p1s0}"
PHC="${PHC:-/dev/ptp0}"
PASS=0; FAIL=0
ok()   { echo "  [PASS] $*"; PASS=$((PASS+1)); }
bad()  { echo "  [FAIL] $*"; FAIL=$((FAIL+1)); }
head1() { echo; echo "=== $* ==="; }

SUDO=""
if [[ $EUID -ne 0 ]]; then SUDO="sudo"; fi

# ---- 1. 服务状态 ----
head1 "1/5 PTP 服务状态"
for s in ptp4l-gm phc2sys-gm slam-pipeline jetson-clocks ntp-once; do
  if systemctl is-active --quiet "$s" 2>/dev/null; then ok "$s active"; else bad "$s 未运行"; fi
done
if systemctl is-active --quiet systemd-timesyncd 2>/dev/null; then
  bad "systemd-timesyncd 仍在运行（运行期时钟阶跃风险）"
else
  ok "systemd-timesyncd 已停用（时钟冻结）"
fi

# ---- 2. GM 角色 ----
head1 "2/5 ptp4l 主钟角色"
if journalctl -u ptp4l-gm --no-pager -n 60 2>/dev/null | grep -qi 'assuming the grand master role'; then
  ok "ptp4l 已 assuming the grand master role"
else
  bad "未见 grand master 角色，检查 ptp4l-gm 日志"
fi

# ---- 3. PHC 偏差 ----
head1 "3/5 PHC 与系统钟偏差（目标 < 1us）"
off=$($SUDO phc_ctl "$NIC" cmp 2>/dev/null | grep -oE 'offset from CLOCK_REALTIME is -?[0-9]+ns' | grep -oE -- '-?[0-9]+' | head -1)
if [[ -n "$off" ]]; then
  abs=${off#-}; abs=${abs#+}
  if [[ "$abs" -lt 1000 ]]; then ok "PHC offset = ${off} ns"; else bad "PHC offset = ${off} ns（过大）"; fi
else
  bad "无法读取 PHC 偏差（phc_ctl 需 root）"
fi

# ---- 4. 雷达加入 PTP 域（抓 peer delay req，clock id 34:91:f0...） ----
head1 "4/5 MID360 是否加入 PTP 域（抓雷达 peer delay req）"
echo "  正在抓包 12s，请稍候..."
pcap=$($SUDO timeout 12 tcpdump -i "$NIC" -nn -c 20 'ether proto 0x88f7 or ether host 01:80:c2:00:00:0e' 2>/dev/null)
radar=$(printf '%s\n' "$pcap" | grep -i 'peer delay req' | grep -i '0x3491f0' | head -1)
if [[ -n "$radar" ]]; then
  ok "抓到雷达(34:91:f0...)发出的 peer delay req，MID360 已作为 PTP 从钟加入域"
else
  echo "$pcap" | grep -i 'peer delay req' | tail -2 || true
  bad "未抓到雷达 peer delay req——MID360 可能未在 Livox Viewer 2 里把 Time Sync 切到 PTP"
fi

# ---- 5. 开机自检结果 ----
head1 "5/5 SLAM 开机时间戳对齐自检"
verify=$(journalctl -u slam-pipeline --no-pager -n 400 2>/dev/null | grep '自检结果' | tail -1)
if [[ -n "$verify" ]]; then
  echo "  $verify"
  if printf '%s' "$verify" | grep -q 'RESULT=PASS'; then ok "自检 RESULT=PASS"; else bad "自检非 PASS"; fi
else
  bad "未找到自检结果行"
fi
ages=$(journalctl -u slam-pipeline --no-pager -n 400 2>/dev/null | grep '雷达输入时基' | tail -1)
[[ -n "$ages" ]] && echo "  $ages"

# ---- 汇总 ----
head1 "验收汇总"
echo "  PASS=$PASS  FAIL=$FAIL"
if [[ "$FAIL" -eq 0 ]]; then
  echo "  >>> 硬件 PTP 时间戳对齐链路端到端成立 <<<"
else
  echo "  >>> 存在 $FAIL 项失败，请按上面提示逐项排查 <<<"
fi
exit 0
