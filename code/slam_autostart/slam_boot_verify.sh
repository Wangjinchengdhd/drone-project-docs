#!/usr/bin/env bash
# =============================================================================
# slam_boot_verify.sh
# 开机(或链路重建)后自动录一段包, 独立复核时间戳对齐是否仍然成立。
# 由 slam_pipeline.sh 「同步」调用, 且必须在 odom_bridge 启动之前完成:
# 录包结束写缓存时会造成 /Odometry 单帧间隔 >1s, 若 bridge 已在运行会被判
# sample_gap 并永久 latched。放在 bridge 之前可彻底避免(2026-11-23 实测)。
# 只报告, 绝不改写任何配置。原因见 slam_pipeline.sh 顶部说明:
# 0.692544 那次错误就是「自动标定 -> 自动写回」造成的, 这里不做写回。
#
# 判据:
#   A) calib_ts_offset_bag.py 独立扫描输出 OFFSET=0.00 (与固化配置一致)
#   B) check_deskew.py 0 的「当前配置」行: 零覆盖帧 0/N, 每帧可用 IMU >= 10
# 结果写到 logs/boot_verify_<时间戳>.log 与 logs/last_verify.txt
# =============================================================================
source /opt/ros/humble/setup.bash
source /home/jetson/livox_lidar_driver/ws_livox/install/setup.bash
export ROS_DOMAIN_ID=99

BASE=/home/jetson/slam_autostart
SCRIPTS=/home/jetson/slam_scripts
LOG=$BASE/logs
BAG=/tmp/slam_boot_verify_bag
STAMP=$(date +%Y%m%d_%H%M%S)
OUT=$LOG/boot_verify_$STAMP.log
# 2026-11-24 提速: 录包 12s -> 8s (约 80 帧点云 / 1600 条 IMU, 判据统计量充足)
RECORD_SEC=${RECORD_SEC:-8}

mkdir -p "$LOG"
log() { printf '[%s] %s\n' "$(date '+%F %T')" "$*" | tee -a "$OUT"; }

log "=== 开机时间戳对齐自检 (录包 ${RECORD_SEC}s, 只报告不改写) ==="
rm -rf "$BAG"

# -d 是分片时长不是总时长, 必须用 timeout 限时(11-20 踩过坑)
timeout -s INT -k 3 "$RECORD_SEC" ros2 bag record -o "$BAG" -s sqlite3 \
  --max-cache-size 200000000 /livox/imu /livox/lidar \
  > "$LOG/boot_verify_record.log" 2>&1

if ! ls "$BAG"/*.db3 >/dev/null 2>&1; then
  log "RESULT=FAIL  录包失败, 无 .db3 (见 boot_verify_record.log)"
  echo "RESULT=FAIL  TIME=$STAMP  REASON=no_bag" > "$LOG/last_verify.txt"
  exit 1
fi

# ---- A) 独立标定器: 应复算回 0.00 ----
CAL=$(python3 "$SCRIPTS/calib_ts_offset_bag.py" "$BAG/*.db3" 2>&1)
printf '%s\n' "$CAL" >> "$OUT"
OFF=$(printf '%s\n' "$CAL" | grep -oE '^OFFSET=[-0-9.]+' | tail -1 | cut -d= -f2)
CAL_OK=0
if [[ -n "$OFF" ]] && awk -v v="$OFF" 'BEGIN{ exit !(v+0 >= -0.01 && v+0 <= 0.01) }'; then
  CAL_OK=1
  log "  OK  独立标定 OFFSET=$OFF (与固化配置 0.00 一致)"
else
  log "  FAIL 独立标定 OFFSET=[${OFF:-无输出}] 与固化配置不一致, 需人工检查"
fi

# ---- B) 去畸变可行性: 当前配置那行应零覆盖 0/N 且中位数 >= 10 ----
DESK=$(python3 "$SCRIPTS/check_deskew.py" 0 "$BAG/*.db3" 2>&1)
printf '%s\n' "$DESK" >> "$OUT"
LINE=$(printf '%s\n' "$DESK" | grep '当前配置' | head -1)
MED=$(printf '%s\n' "$LINE" | awk '{print $2}')
ZERO=$(printf '%s\n' "$LINE" | awk '{print $3}' | cut -d/ -f1)
TOTAL=$(printf '%s\n' "$LINE" | awk '{print $3}' | cut -d/ -f2)
DESK_OK=0
if [[ -n "$MED" && -n "$ZERO" ]] \
   && [[ "$ZERO" == "0" ]] \
   && awk -v m="$MED" 'BEGIN{ exit !(m+0 >= 10) }'; then
  DESK_OK=1
  log "  OK  去畸变可行性: 每帧 IMU 中位数=$MED, 零覆盖 $ZERO/${TOTAL:-?}"
else
  log "  FAIL 去畸变可行性: 中位数=[${MED:-?}] 零覆盖=[${ZERO:-?}]/${TOTAL:-?}"
fi

if (( CAL_OK == 1 && DESK_OK == 1 )); then
  log "RESULT=PASS 时间戳对齐成立, 无需任何改动"
  echo "RESULT=PASS  TIME=$STAMP  OFFSET=$OFF  MED=$MED  ZERO=$ZERO/$TOTAL" \
    > "$LOG/last_verify.txt"
  RESULT=0
else
  log "RESULT=FAIL 时间戳对齐未通过, 请人工复核(本脚本不会自动改配置)"
  echo "RESULT=FAIL  TIME=$STAMP  OFFSET=${OFF:-NA}  MED=${MED:-NA}  ZERO=${ZERO:-NA}/$TOTAL" \
    > "$LOG/last_verify.txt"
  RESULT=1
fi

rm -rf "$BAG"
# 只保留最近 3 份详细报告
ls -1t "$LOG"/boot_verify_*.log 2>/dev/null | tail -n +4 | xargs -r rm -f
log "=== 自检结束 (详见 $OUT) ==="
exit "$RESULT"
