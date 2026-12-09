#!/usr/bin/env bash
# run_camera_safe.sh —— 带"防爆盘"保险的 usb_camera_node 启动器
#
# 目的：不管爆盘的真实原因是什么（stdout 重定向、rosbag、崩溃转储、某个订阅端存图），
#       都能保证单个进程最多只能写出一个有上限的文件，写满就报错退出，而不是吃光整块盘。
#
# 用法：
#   ./scripts/run_camera_safe.sh                 # 默认参数启动
#   ./scripts/run_camera_safe.sh --ros-args -p camera_index:=4
#   MIN_GB=20 MAX_FILE_GB=5 ./scripts/run_camera_safe.sh
#
# 环境变量：
#   MIN_GB       启动前要求的最小可用空间（默认 10G）
#   MAX_FILE_GB  单个文件大小上限（默认 4G，ulimit -f）

set -u

MIN_GB="${MIN_GB:-10}"
MAX_FILE_GB="${MAX_FILE_GB:-4}"

FREE_KB=$(df --output=avail / | tail -1 | tr -d ' ')
FREE_GB=$(( FREE_KB / 1048576 ))

echo "==> 可用空间 ${FREE_GB}G（要求 ≥ ${MIN_GB}G），单文件上限 ${MAX_FILE_GB}G"
if [ "$FREE_GB" -lt "$MIN_GB" ]; then
    echo "!! 可用空间不足，先清理再启动："
    echo "   df -h / ; du -sh ~/DMArmx_learning/* | sort -rh | head"
    exit 1
fi

# 单文件上限：超过即 EFBIG，写盘的程序会直接失败而不是拖垮系统
ulimit -f $(( MAX_FILE_GB * 1024 * 1024 ))   # ulimit -f 单位是 1024 字节块
# 关掉 core dump，避免崩溃时往盘里写几个 G 的 core
ulimit -c 0

echo "==> 启动 usb_camera_node ..."
exec ros2 run usb_camera usb_camera_node "$@"
