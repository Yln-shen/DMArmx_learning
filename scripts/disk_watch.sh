#!/usr/bin/env bash
# disk_watch.sh —— 抓出"到底是谁在写磁盘"
#
# 用途：运行 usb_camera_node（或任何怀疑爆盘的程序）之前先启动本脚本，
#       它会周期性采样每个进程的 /proc/<pid>/io 写入增量，打印 top 写入者，
#       并在可用空间骤降时把该进程「正在写的文件」一并 dump 出来。
#
# 用法：
#   ./scripts/disk_watch.sh                  # 默认 3 秒采样，一直跑，Ctrl-C 结束
#   INTERVAL=1 LOGDIR=~/.disk_watch ./scripts/disk_watch.sh    # 1 秒采样
#   ALERT_DROP_MB=200 ./scripts/disk_watch.sh # 单周期掉 200MB 就抓现场
#
# 输出：日志文件路径在启动时打印，同时在终端实时显示。
# 采样只读 /proc 与 lsof，不改动任何东西。

set -u

INTERVAL="${INTERVAL:-3}"        # 采样间隔（秒）
ALERT_DROP_MB="${ALERT_DROP_MB:-100}"  # 单周期可用空间下降超过该值 -> 抓现场
LOGDIR="${LOGDIR:-$HOME/DMArmx_learning/.disk_watch}"
mkdir -p "$LOGDIR" || exit 1
LOG="$LOGDIR/watch_$(date +%Y%m%d_%H%M%S).log"

# 同时把输出写到日志和终端
exec > >(tee -a "$LOG") 2>&1

echo "==> 日志: $LOG"
echo "==> 每 ${INTERVAL}s 采样一次，单周期掉 ${ALERT_DROP_MB}MB 以上抓现场"
echo "==> 现在开始跑你的 usb_camera_node，Ctrl-C 停止监视"

declare -A PREV_IO PREV_CMD
FREE_KB=$(df --output=avail / | tail -1 | tr -d ' ')

fmt_mb() { awk -v b="$1" 'BEGIN{printf "%.1f MB", b/1048576}'; }

while true; do
    sleep "$INTERVAL"

    TS=$(date '+%F %T')
    CUR_FREE_KB=$(df --output=avail / | tail -1 | tr -d ' ')
    DROP_KB=$(( FREE_KB - CUR_FREE_KB ))
    FREE_GB=$(awk -v k="$CUR_FREE_KB" 'BEGIN{printf "%.1f", k/1048576}')

    # ---- 采集本轮每个进程的累计写入字节 ----
    : > /tmp/.dw_tmp.$$
    for pid_dir in /proc/[0-9]*; do
        pid=${pid_dir#/proc/}
        [ -r "$pid_dir/io" ] || continue
        w=$(awk '/^write_bytes:/{print $2; exit}' "$pid_dir/io" 2>/dev/null) || continue
        [ -n "${w:-}" ] || continue
        if [ -n "${PREV_IO[$pid]:-}" ]; then
            d=$(( w - PREV_IO[$pid] ))
            [ "$d" -gt 0 ] || continue
            cmd=$(tr '\0' ' ' < "$pid_dir/cmdline" 2>/dev/null | cut -c1-120)
            [ -n "$cmd" ] || cmd="[${pid}] $(cat "$pid_dir/comm" 2>/dev/null)"
            printf '%s\t%s\t%s\n' "$d" "$pid" "$cmd" >> /tmp/.dw_tmp.$$
        fi
        PREV_IO[$pid]=$w
    done

    TOTAL=$(awk -F'\t' '{s+=$1} END{print s+0}' /tmp/.dw_tmp.$$)
    echo "-------- $TS | 可用 ${FREE_GB}G | 本周期总写入 $(fmt_mb "$TOTAL") | 本周期可用变化 $(fmt_mb $(( DROP_KB * 1024 )))"

    TOP=$(sort -rn /tmp/.dw_tmp.$$ 2>/dev/null | head -5)
    if [ -n "$TOP" ]; then
        echo "$TOP" | while IFS=$'\t' read -r d pid cmd; do
            printf '   %10s  pid=%-7s %s\n' "$(fmt_mb "$d")" "$pid" "$cmd"
        done
    fi

    # ---- 可用空间骤降 -> 抓现场 ----
    if [ "$DROP_KB" -ge $(( ALERT_DROP_MB * 1024 )) ] && [ -s /tmp/.dw_tmp.$$ ]; then
        echo "!!! 可用空间单周期下降 $(fmt_mb $(( DROP_KB * 1024 ))) —— 抓取写文件现场"
        sort -rn /tmp/.dw_tmp.$$ | head -5 | while IFS=$'\t' read -r d pid cmd; do
            echo "   [pid $pid] $cmd"
            lsof -p "$pid" 2>/dev/null | awk 'NR==1 || $4 ~ /[0-9]+[uw]/' | head -20 | sed 's/^/      /'
        done
    fi

    rm -f /tmp/.dw_tmp.$$
    FREE_KB=$CUR_FREE_KB

    # ---- 自动退出：可用空间 < 5G 提示（不杀进程，避免误伤）----
    if [ "$CUR_FREE_KB" -lt $(( 5 * 1048576 )) ]; then
        echo "!!!!! 警告：根分区可用空间已低于 5G，建议立刻停掉正在跑的任务"
    fi
done
