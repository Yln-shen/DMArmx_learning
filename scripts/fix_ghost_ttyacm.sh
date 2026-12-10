#!/usr/bin/env bash
# fix_ghost_ttyacm.sh —— 消除机械臂串口编号漂移 / "幽灵 /dev/ttyACM1"
#
# 症状：HDSC CDC 适配器（2e88:4603）时而 ttyACM0、时而 ttyACM1，还出现过
#       /dev/ttyACM0 已死、真设备挂在 ttyACM1 的情况。
#
# 根因（2026-12-09 内核日志）：
#   1) ModemManager 把这台 CDC 设备当成"调制解调器候选"（ID_MM_CANDIDATE=1），
#      插入后就 open + 发 AT 指令探测；探测期间的写 URB 在设备拔出时失败：
#        cdc_acm 3-6.1:1.1: acm_start_wb - usb_submit_urb(write bulk) failed: -19
#   2) 这个错误路径上 cdc_acm 没有归还 tty 编号，下一次枚举就从 0 漂到 1，
#      本次开机再也不会回到 0 —— 于是出现"幽灵 ttyACM1"。
#
# 本脚本做三件事：
#   A. 在 99-dm-can.rules 里让 ModemManager 彻底忽略这个设备（治本）
#   B. 保留 /dev/dm_can 稳定链接（与编号无关）
#   C. 重载规则并重启 ModemManager，然后打印验证结果
#
# 用法：sudo bash scripts/fix_ghost_ttyacm.sh
#       （可选）再加 --disable-mm 直接停用 ModemManager，适用于不用 4G 上网卡的机器

set -euo pipefail

RULE=/etc/udev/rules.d/99-dm-can.rules

if [ "$(id -u)" -ne 0 ]; then
    echo "需要 root：sudo bash $0" >&2
    exit 1
fi

echo "==> 备份原规则到 ${RULE}.bak"
[ -f "$RULE" ] && cp -a "$RULE" "${RULE}.bak.$(date +%Y%m%d_%H%M%S)"

echo "==> 写入新规则"
cat > "$RULE" <<'EOF'
# DM_Armx 的 USB-CAN 适配器（HDSC CDC Device, 2e88:4603, serial 00000000050C）
# 目的 1：不管插拔顺序，设备名固定为 /dev/dm_can（不依赖 ttyACM0/1 的编号）
# 目的 2：ID_MM_DEVICE_IGNORE 让 ModemManager 不要去探测它。
#         ModemManager 会把这个 CDC 口当调制解调器，open+发 AT 指令；
#         探测写 URB 在设备掉线时失败（acm_start_wb -19），cdc_acm 会泄漏
#         tty 编号，导致设备从 ttyACM0 漂到 ttyACM1（"幽灵串口"）。
SUBSYSTEM=="tty", ATTRS{idVendor}=="2e88", ATTRS{idProduct}=="4603", ATTRS{serial}=="00000000050C", ENV{ID_MM_DEVICE_IGNORE}="1", ENV{ID_MM_PORT_IGNORE}="1", SYMLINK+="dm_can", GROUP="dialout", MODE="0666"
EOF

echo "==> 重载 udev 规则"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=change
sleep 1

echo "==> 重启 ModemManager 让忽略标记生效"
systemctl restart ModemManager || true
sleep 2

if [ "${1:-}" = "--disable-mm" ]; then
    echo "==> 停用 ModemManager（不用 4G 上网卡时的最彻底做法）"
    systemctl disable --now ModemManager
fi

echo
echo "==> 验证"
echo -n "   串口节点:      "; ls -l /dev/ttyACM* /dev/dm_can 2>/dev/null | tr '\n' ' '; echo
echo -n "   dm_can 指向:   "; readlink -f /dev/dm_can 2>/dev/null || echo "(不存在，检查设备是否插好)"
echo "   ID_MM 相关属性（应为空）："
udevadm info -q property -n /dev/dm_can 2>/dev/null | grep -i "^ID_MM" || echo "      （无，已忽略 ✔）"
echo
echo "完成后请拔插一次适配器，再执行："
echo "   journalctl -u ModemManager -b | grep -i ttyacm     # 应该不再有探测记录"
echo "   ls -l /dev/dm_can /dev/ttyACM*                     # 编号即使变，dm_can 始终正确"
