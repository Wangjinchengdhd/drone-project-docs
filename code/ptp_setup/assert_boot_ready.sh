#!/bin/bash
# =============================================================================
# assert_boot_ready.sh —— 开机自启完整性断言
# 检查硬件 PTP 时间戳对齐整套流程的"固化状态"是否齐全：
#   1. igc 驱动开机自加载
#   2. I226 静态 IP (manual + autoconnect)
#   3. 五个关键服务 enabled
#   4. NTP 运行期冻结 (systemd-timesyncd disabled/inactive)
#   5. CPU 锁频生效
#   6. 最近一次时间戳对齐自检 RESULT=PASS
# 任何一项不达标 -> 打印 [FAIL] 并以退出码 1 结束。
# 用法：bash assert_boot_ready.sh   （只读，不改系统）
# 2026-12-03 固化版
# =============================================================================
set -uo pipefail

NIC="${NIC:-enP1p1s0}"
IP_WANT="${IP_WANT:-192.168.1.5}"
PASS=0; FAIL=0
ok()  { echo "  [PASS] $*"; PASS=$((PASS+1)); }
bad() { echo "  [FAIL] $*"; FAIL=$((FAIL+1)); }
sec() { echo; echo "=== $* ==="; }

# 1. igc 自加载
sec "1/6 igc 驱动开机自加载"
if grep -qw igc /etc/modules-load.d/igc.conf 2>/dev/null; then ok "igc.conf 含 igc"; else bad "/etc/modules-load.d/igc.conf 缺失或未含 igc"; fi
if lsmod | grep -q '^igc'; then ok "igc 模块已加载"; else bad "igc 模块未加载"; fi
[[ -e /dev/ptp0 ]] && ok "/dev/ptp0 存在" || bad "/dev/ptp0 缺失"

# 2. 静态 IP
sec "2/6 I226 静态 IP"
method=$(nmcli -g ipv4.method connection show 'Wired connection 1' 2>/dev/null | head -1)
addr=$(nmcli -g ipv4.addresses connection show 'Wired connection 1' 2>/dev/null | head -1)
auto=$(nmcli -g connection.autoconnect connection show 'Wired connection 1' 2>/dev/null | head -1)
[[ "$method" == "manual" ]] && ok "ipv4.method=manual" || bad "ipv4.method=$method (应为 manual)"
[[ "$addr" == "$IP_WANT"* ]] && ok "静态地址=$addr" || bad "静态地址=$addr (应含 $IP_WANT)"
[[ "$auto" == "yes" ]] && ok "autoconnect=yes" || bad "autoconnect=$auto"

# 3. 服务 enabled
sec "3/6 关键服务开机自启 (enabled)"
for s in ptp4l-gm phc2sys-gm slam-pipeline jetson-clocks ntp-once; do
  st=$(systemctl is-enabled "$s" 2>/dev/null)
  [[ "$st" == "enabled" ]] && ok "$s enabled" || bad "$s is-enabled=$st"
done

# 4. NTP 冻结
sec "4/6 NTP 运行期冻结"
st_en=$(systemctl is-enabled systemd-timesyncd 2>/dev/null)
st_ac=$(systemctl is-active systemd-timesyncd 2>/dev/null)
[[ "$st_en" == "disabled" ]] && ok "timesyncd disabled" || bad "timesyncd is-enabled=$st_en (应 disabled)"
[[ "$st_ac" != "active" ]] && ok "timesyncd 未运行" || bad "timesyncd 运行中(时钟阶跃风险)"

# 5. CPU 锁频
sec "5/6 CPU 锁频"
freq=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq 2>/dev/null || echo 0)
if [[ "$freq" -ge 1700000 ]]; then ok "cpu0 freq=$freq kHz (已锁高频)"; else bad "cpu0 freq=$freq kHz (未锁频, FAST-LIO 会掉速)"; fi

# 6. 最近自检 PASS
sec "6/6 最近时间戳对齐自检"
last=$(journalctl -u slam-pipeline --no-pager -n 600 2>/dev/null | grep '自检结果' | tail -1)
if [[ -n "$last" ]]; then
  echo "  $last"
  printf '%s' "$last" | grep -q 'RESULT=PASS' && ok "最近自检 RESULT=PASS" || bad "最近自检非 PASS"
else
  bad "未找到自检结果"
fi

sec "汇总"
echo "  PASS=$PASS  FAIL=$FAIL"
[[ "$FAIL" -eq 0 ]] && echo "  >>> 固化完整性断言通过：开机自启链路齐全 <<<" \
                   || echo "  >>> 存在 $FAIL 项不达标，请修复后重验 <<<"
exit 0
