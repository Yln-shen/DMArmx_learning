#!/usr/bin/env bash
# Phase 1 验收：lifecycle_manager 的顺序激活 / 掉线降级 / 逆序停止 / 退出码
#
# 用法（先把环境准备好）：
#   pixi shell
#   source install/setup.bash
#   bash src/dm_armx_lifecycle/test/manager_smoke_test.sh
#
# 依赖：ros2 (lifecycle / topic / service call)、python3 (rclpy)
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
FAKE="$ROOT/src/dm_armx_lifecycle/test/fake_lifecycle_nodes.py"
WORK="$(mktemp -d)"
PIDS=()
PASS=0
FAIL=0

cleanup() {
    for pid in "${PIDS[@]:-}"; do
        kill -9 "$pid" 2>/dev/null
    done
    rm -rf "$WORK"
}
trap cleanup EXIT

check() {  # 名称 期望 实际
    if [[ "$2" == "$3" ]]; then
        echo "  PASS  $1"
        PASS=$((PASS + 1))
    else
        echo "  FAIL  $1（期望 '$2'，实际 '$3'）"
        FAIL=$((FAIL + 1))
    fi
}

state_of() { timeout 5 ros2 lifecycle get "/$1" 2>/dev/null | awk '{print $1}'; }

wait_state() {  # 节点 期望状态 超时秒
    local node="$1" want="$2" deadline=$((SECONDS + ${3:-20}))
    while ((SECONDS < deadline)); do
        if [[ "$(state_of "$node")" == "$want" ]]; then
            return 0
        fi
        sleep 0.2
    done
    return 1
}

echo "== 1. 起 3 个假 lifecycle 节点 =="
python3 "$FAKE" fake_a --delay=0.2 >"$WORK/a.log" 2>&1 & PIDS+=($!)
python3 "$FAKE" fake_b >"$WORK/b.log" 2>&1 & PIDS+=($!)
python3 "$FAKE" fake_c >"$WORK/c.log" 2>&1 & PIDS+=($!)
sleep 1.5

cat >"$WORK/params.yaml" <<'YAML'
lifecycle_manager:
  ros__parameters:
    autostart: true
    startup_timeout: 20.0
    transition_timeout: 5.0
    health_period: 0.5
    shutdown_on_terminal_exit: false
    managed_nodes: [fake_a, fake_b, fake_c]
    terminal_nodes: []
    preflight: []
YAML

echo "== 2. 起管理器 =="
ros2 run dm_armx_lifecycle lifecycle_manager --ros-args \
    --params-file "$WORK/params.yaml" >"$WORK/mgr.log" 2>&1 &
MGR_PID=$!
PIDS+=("$MGR_PID")

echo "== 3. 顺序激活 =="
if wait_state fake_c active 30; then
    check "三个节点都到 active" "active active active" \
        "$(state_of fake_a) $(state_of fake_b) $(state_of fake_c)"
else
    check "三个节点都到 active" "active active active" \
        "$(state_of fake_a) $(state_of fake_b) $(state_of fake_c)"
fi

ORDER="$(grep -oE '\[[0-9]+/3\] [a-z_]+' "$WORK/mgr.log" | awk '{print $2}' | tr '\n' ' ' | sed 's/ $//')"
check "激活顺序 = fake_a fake_b fake_c" "fake_a fake_b fake_c" "$ORDER"

STATUS="$(timeout 5 ros2 topic echo /lifecycle_manager/status --once --field data --qos-reliability reliable --qos-durability transient_local 2>/dev/null | head -1)"
check "状态话题 = ACTIVE" "ACTIVE" "$STATUS"

echo "== 4. 掉线降级（kill -9 fake_b）=="
kill -9 "${PIDS[1]}" 2>/dev/null
sleep 2.5
STATUS="$(timeout 5 ros2 topic echo /lifecycle_manager/status --once --field data --qos-reliability reliable --qos-durability transient_local 2>/dev/null | head -1)"
check "掉线后状态 = DEGRADED" "DEGRADED" "$STATUS"

echo "== 5. 逆序停止 =="
timeout 10 ros2 service call /lifecycle_manager/stop std_srvs/srv/Trigger >/dev/null 2>&1
sleep 2.5
check "stop 后 fake_a 回到 unconfigured" "unconfigured" "$(state_of fake_a)"
check "stop 后 fake_c 回到 unconfigured" "unconfigured" "$(state_of fake_c)"

echo "== 6. 管理器退出码 =="
# 看门狗：10 s 还没退出就判失败，避免整个脚本卡死
( sleep 10; kill -0 "$MGR_PID" 2>/dev/null && kill -9 "$MGR_PID" 2>/dev/null ) &
WATCHDOG=$!
wait "$MGR_PID" 2>/dev/null
MGR_CODE=$?
kill "$WATCHDOG" 2>/dev/null
check "管理器正常退出（0）" "0" "$MGR_CODE"

if [[ "$FAIL" -ne 0 && -f "$WORK/mgr.log" ]]; then
    echo
    echo "---- lifecycle_manager 日志（失败时自动打印）----"
    tail -50 "$WORK/mgr.log"
fi

echo
echo "结果：$PASS 通过，$FAIL 失败"
[[ "$FAIL" -eq 0 ]] || exit 1
