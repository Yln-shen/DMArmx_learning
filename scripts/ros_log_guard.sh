#!/usr/bin/env bash
# ros_log_guard.sh —— 给 ~/.ros/log 加一道闸，防止某个节点刷日志把盘写满
#
# 相比 crontab 里那行 `find ~/.ros/log -name "*.log" -size +200M -delete`，这里改了三处：
#   1) 用 truncate 而不是 delete：如果日志正被进程打开着，rm 只是去掉目录项，
#      空间要等进程退出才释放（上周那 90GB "凭空消失又凭空回来" 就是这个坑）；
#      truncate 会立刻把块还给文件系统，进程继续写也只是重新长。
#   2) 默认 1 分钟跑一次，而不是 1 小时：实测刷屏速度 7~9 MB/s，
#      一小时才清一次的话，中间能写掉 25~32 GB，清完盘也可能已经满了。
#   3) 除了单文件上限，还有目录总量上限，超了删最旧的、且已关闭的日志。
#
# 用法：
#   ./scripts/ros_log_guard.sh            # 正常执行
#   DRY_RUN=1 ./scripts/ros_log_guard.sh  # 只看会做什么，不动手
#   MAX_MB=100 TOTAL_MB=512 ./scripts/ros_log_guard.sh
#
# 环境变量：ROS_LOG_DIR / MAX_MB（单文件，默认 200）/ TOTAL_MB（目录，默认 1024）/ DRY_RUN

set -u

LOG_DIR="${ROS_LOG_DIR:-$HOME/.ros/log}"
MAX_MB="${MAX_MB:-200}"
TOTAL_MB="${TOTAL_MB:-1024}"
DRY_RUN="${DRY_RUN:-0}"

[ -d "$LOG_DIR" ] || exit 0

say() { echo "[ros-log-guard $(date '+%F %T')] $*"; }

# 文件是否还被某个进程打开着（决定要不要用 rm 之外的方式处理）
is_open() {
    command -v lsof >/dev/null 2>&1 && lsof -- "$1" >/dev/null 2>&1
}

trimmed=0

# ---------- 1) 单文件超限：truncate，不管有没有被占着都安全 ----------
while IFS= read -r -d '' f; do
    [ -f "$f" ] || continue
    size_mb=$(( $(stat -c%s "$f" 2>/dev/null || echo 0) / 1048576 ))
    [ "$size_mb" -ge "$MAX_MB" ] || continue
    if [ "$DRY_RUN" = "1" ]; then
        say "DRY: 会截断 $f（${size_mb}MB）"
        continue
    fi
    if truncate -s 0 "$f" 2>/dev/null; then
        say "已截断 $f（原 ${size_mb}MB）"
        trimmed=$(( trimmed + 1 ))
    else
        say "截断失败（可能不可写）：$f"
    fi
done < <(find "$LOG_DIR" -maxdepth 2 -type f -name '*.log' -size +"$(( MAX_MB - 1 ))M" -print0 2>/dev/null)

# ---------- 2) 目录总量超限：删最旧的、没有被占用的日志 ----------
total_mb=$(du -sm "$LOG_DIR" 2>/dev/null | cut -f1)
total_mb=${total_mb:-0}
if [ "$total_mb" -gt "$TOTAL_MB" ]; then
    say "目录总量 ${total_mb}MB 超过 ${TOTAL_MB}MB，开始清理最旧的日志"
    while IFS= read -r f; do
        [ -f "$f" ] || continue
        total_mb=$(du -sm "$LOG_DIR" 2>/dev/null | cut -f1); total_mb=${total_mb:-0}
        [ "$total_mb" -gt "$TOTAL_MB" ] || break
        if is_open "$f"; then
            # 被占用的交给上面的 truncate 逻辑，这里只 truncate 不删
            [ "$DRY_RUN" = "1" ] || truncate -s 0 "$f" 2>/dev/null
            continue
        fi
        if [ "$DRY_RUN" = "1" ]; then
            say "DRY: 会删除 $f"
        else
            rm -f -- "$f" && say "已删除 $f"
        fi
    done < <(find "$LOG_DIR" -maxdepth 2 -type f -name '*.log' -printf '%T@ %p\0' 2>/dev/null | sort -z -n | cut -z -d' ' -f2-)
fi

# ---------- 3) 有动作就弹个桌面通知（失败也无所谓） ----------
if [ "$trimmed" -gt 0 ] && [ "$DRY_RUN" != "1" ] && command -v notify-send >/dev/null 2>&1; then
    notify-send -u normal "ros-log-guard" "已清理 ${trimmed} 个超限的 ROS 日志，释放约 ${trimmed}x 份空间" 2>/dev/null || true
fi

[ "$DRY_RUN" = "1" ] || say "巡检完成：目录 ${total_mb}MB / 上限 ${TOTAL_MB}MB，单文件上限 ${MAX_MB}MB"
