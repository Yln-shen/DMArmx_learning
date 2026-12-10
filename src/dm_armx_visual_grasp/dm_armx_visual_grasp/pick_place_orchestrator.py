"""pick_place_orchestrator：等视觉目标稳定 → 触发一次 MTC pick&place。

它是 lifecycle 节点，由 lifecycle_manager **最后一个**激活
------------------------------------------------------------
启动顺序不再由它自己判断：管理器先做 preflight（move_group / 控制器 / 相机等非
lifecycle 依赖），再把 detector → vision_bridge → gripper → MTC 按依赖顺序拉起来，
最后才 activate 本节点。所以这里不再需要任何"等依赖"的探针，只剩三态：

    WAIT_TARGET  连续 stable_frames 帧位置/yaw 散布在容差内 → DISPATCHED
    DISPATCHED   调 /pick_place/run，最多等 result_timeout（整条任务约 4 min）
    DONE/FAILED  发布状态，进程退出（terminal 节点，管理器视为正常收尾）

每段超时都从"进入该阶段"开始算，不是从进程启动开始算。

退出码（给 CI / 上层调度用）
----------------------------
  0  成功
  3  激活后 target_timeout 内没有稳定目标
  4  MTC 返回失败 / 调用异常 / 结果超时
  5  派发瞬间服务消失

为什么稳定判定放在这里而不是 bridge：bridge 只管"每帧算一个点"，保持无状态；
"什么时候可以抓"是流程决策。

为什么 cube_size 取 2*z：bridge 按 z = cube_size/2 算目标点，所以 2*z 恒等于尺寸，
不引入第二个参数源。
"""

import math
import sys
import time
from collections import deque

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from dm_armx_interfaces.srv import PickPlace

# 阶段名同时是 /pick_place/state 话题的内容，外部（HMI / CI / RViz）可以直接看
PHASE_IDLE = 'IDLE'
PHASE_WAIT_TARGET = 'WAIT_TARGET'
PHASE_DISPATCHED = 'DISPATCHED'
PHASE_DONE = 'DONE'
PHASE_FAILED = 'FAILED'


def yaw_mean(yaws):
    """方块 90° 对称：yaw 与 yaw±k·90° 等价，不能在实数轴上直接平均。

    用 4θ 的圆周平均（周期 π/2 映射回 2π），结果落在 [-45°, 45°)。
    否则 -45.5° 与 +44.5° 这两个等价解会被平均成 0°（错 45°）。
    """
    s = sum(math.sin(4.0 * y) for y in yaws)
    c = sum(math.cos(4.0 * y) for y in yaws)
    return 0.25 * math.atan2(s, c)


def yaw_dev(y, m):
    """相对均值 m 的等价类内偏差（弧度）。"""
    d = (4.0 * (y - m) + math.pi) % (2.0 * math.pi) - math.pi
    return abs(d) * 0.25


class PickPlaceOrchestrator(LifecycleNode):
    def __init__(self):
        super().__init__('pick_place_orchestrator')

        # 参数在 __init__ 声明，configure 之前 `ros2 param get` 也能看到
        self.declare_parameter('target_topic', '/vision/target')
        self.declare_parameter('service_name', '/pick_place/run')
        self.declare_parameter('state_topic', '/pick_place/state')

        self.declare_parameter('stable_frames', 5)
        self.declare_parameter('stable_pos_tol', 0.005)   # m
        self.declare_parameter('stable_yaw_tol', 0.087)   # rad（5°）

        self.declare_parameter('target_timeout', 30.0)    # 激活后等目标的超时
        self.declare_parameter('result_timeout', 600.0)   # 等 MTC 返回的超时
        self.declare_parameter('tick_period', 0.2)        # 状态机节拍

        self.stable_frames = 5
        self.pos_tol = 0.005
        self.yaw_tol = 0.087
        self.target_timeout = 30.0
        self.result_timeout = 600.0

        self.samples = deque()
        self._phase = PHASE_IDLE
        self._phase_started = time.monotonic()
        self._finished = False
        self.exit_code = 1

        self._state_pub = None
        self._sub_target = None
        self._timer = None
        self._future = None
        self.client = None

        self.get_logger().info(
            'pick_place_orchestrator 已创建（unconfigured）：由 lifecycle_manager 最后激活')

    # ---------------- lifecycle ----------------
    def on_configure(self, _state):
        self.stable_frames = int(self.get_parameter('stable_frames').value)
        self.pos_tol = float(self.get_parameter('stable_pos_tol').value)
        self.yaw_tol = float(self.get_parameter('stable_yaw_tol').value)
        self.target_timeout = float(self.get_parameter('target_timeout').value)
        self.result_timeout = float(self.get_parameter('result_timeout').value)
        self.samples = deque(maxlen=self.stable_frames)

        # transient_local + depth 1：晚启动的订阅者也能立刻看到当前阶段
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_pub = self.create_publisher(
            String, self.get_parameter('state_topic').value, state_qos)
        self.client = self.create_client(
            PickPlace, self.get_parameter('service_name').value)

        self.get_logger().info(
            f'configure 完成: frames={self.stable_frames} '
            f'pos_tol={self.pos_tol * 1000:.0f}mm '
            f'yaw_tol={math.degrees(self.yaw_tol):.0f}° '
            f'target_timeout={self.target_timeout:.0f}s '
            f'result_timeout={self.result_timeout:.0f}s')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, _state):
        self._finished = False
        self.samples.clear()
        self._phase = PHASE_WAIT_TARGET
        self._phase_started = time.monotonic()

        self._sub_target = self.create_subscription(
            PoseStamped, self.get_parameter('target_topic').value,
            self._on_target, 10)
        self._timer = self.create_timer(
            float(self.get_parameter('tick_period').value), self._tick)

        self.get_logger().info(f'activate 完成: 阶段 → {PHASE_WAIT_TARGET}')
        self._publish_state()
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, _state):
        self._stop_io()
        self._phase = PHASE_IDLE
        self.get_logger().info('deactivate 完成: 停止等目标')
        self._publish_state()
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, _state):
        self._stop_io()
        if self._state_pub is not None:
            self.destroy_publisher(self._state_pub)
            self._state_pub = None
        if self.client is not None:
            self.destroy_client(self.client)
            self.client = None
        self._phase = PHASE_IDLE
        self.get_logger().info('cleanup 完成')
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, _state):
        self._stop_io()
        return TransitionCallbackReturn.SUCCESS

    def _stop_io(self):
        if self._timer is not None:
            self.destroy_timer(self._timer)
            self._timer = None
        if self._sub_target is not None:
            self.destroy_subscription(self._sub_target)
            self._sub_target = None

    # ---------------- 状态机 ----------------
    def _tick(self):
        if self._finished:
            return

        phase_elapsed = time.monotonic() - self._phase_started

        if self._phase == PHASE_WAIT_TARGET:
            if phase_elapsed > self.target_timeout:
                self._fail(
                    f'{self.target_timeout:.0f}s 内没有稳定的视觉目标'
                    f'（收到 {len(self.samples)} 帧）：\n'
                    '  - 方块是否在相机视野内、没有被机械臂挡住\n'
                    '  - 相机会不会因为反光/遮挡偶尔漏检（看 /detector/cube_info 频率）',
                    code=3)
            return

        if self._phase == PHASE_DISPATCHED:
            if phase_elapsed > self.result_timeout:
                self._fail(
                    f'{self.result_timeout:.0f}s 内 {self.get_parameter("service_name").value} '
                    '没有返回（MTC 侧可能卡在某个 stage）',
                    code=4)
            return

    def _enter_phase(self, phase):
        self._phase = phase
        self._phase_started = time.monotonic()
        self.get_logger().info(f'阶段 → {phase}')
        self._publish_state()

    def _publish_state(self):
        if self._state_pub is None:
            return
        msg = String()
        msg.data = self._phase
        self._state_pub.publish(msg)

    # ---------------- 目标流 ----------------
    def _on_target(self, msg: PoseStamped):
        if self._finished or self._phase != PHASE_WAIT_TARGET:
            return

        q = msg.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        self.samples.append(
            (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, yaw))
        if len(self.samples) < self.stable_frames:
            return

        xs = [s[0] for s in self.samples]
        ys = [s[1] for s in self.samples]
        zs = [s[2] for s in self.samples]
        yaws = [s[3] for s in self.samples]

        m_yaw = yaw_mean(yaws)
        pos_spread = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
        yaw_spread = max(yaw_dev(y, m_yaw) for y in yaws)
        if pos_spread > self.pos_tol or yaw_spread > self.yaw_tol:
            self.get_logger().info(
                f'散布过大: pos={pos_spread * 1000:.1f}mm '
                f'yaw={math.degrees(yaw_spread):.1f}° '
                f'(阈值 {self.pos_tol * 1000:.0f}mm / {math.degrees(self.yaw_tol):.0f}°)',
                throttle_duration_sec=1.0)
            return

        self._trigger(msg.header.stamp,
                      [sum(xs) / len(xs), sum(ys) / len(ys), sum(zs) / len(zs), m_yaw])

    def _trigger(self, stamp, mean):
        x, y, z, yaw = mean
        cube_size = 2.0 * z          # 见模块注释
        service_name = self.get_parameter('service_name').value

        self._enter_phase(PHASE_DISPATCHED)
        self.get_logger().info(
            f'目标稳定: ({x:.4f}, {y:.4f}, {z:.4f}) yaw={math.degrees(yaw):.1f}° '
            f'cube_size={cube_size:.4f} → 调用 {service_name}')

        if not self.client.service_is_ready() and \
                not self.client.wait_for_service(timeout_sec=2.0):
            self._fail(f'派发瞬间服务 {service_name} 不可用', code=5)
            return

        req = PickPlace.Request()
        req.target.header.stamp = stamp
        req.target.header.frame_id = 'base_link'
        req.target.pose.position.x = float(x)
        req.target.pose.position.y = float(y)
        req.target.pose.position.z = float(z)
        req.target.pose.orientation.z = math.sin(0.5 * yaw)
        req.target.pose.orientation.w = math.cos(0.5 * yaw)
        req.cube_size = float(cube_size)

        self._future = self.client.call_async(req)
        self._future.add_done_callback(self._on_result)

    def _on_result(self, future):
        if self._finished:
            return

        try:
            res = future.result()
        except Exception as exc:                       # noqa: BLE001
            self._fail(f'服务调用异常: {exc}', code=4)
            return

        if res.success:
            self.get_logger().info(f'MTC 返回成功: {res.message}')
            self._finish(0)
        else:
            self._fail(f'MTC 返回失败: {res.message}', code=4)

    # ---------------- 收尾 ----------------
    def _fail(self, message, code):
        self.get_logger().error(message)
        self._finish(code)

    def _finish(self, code):
        if self._finished:
            return
        self._finished = True
        self.exit_code = code
        self._phase = PHASE_DONE if code == 0 else PHASE_FAILED
        self._publish_state()
        self.get_logger().info(f'结束: exit_code={code}（terminal 节点，管理器视为正常收尾）')
        self._stop_io()
        # 一次性任务：直接退出进程，让管理器把"节点消失"当成收尾信号
        rclpy.try_shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceOrchestrator()
    executor = SingleThreadedExecutor()
    # rclpy 的 executor 直接吃节点对象（和 C++ 不同，没有 get_node_base_interface）
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
