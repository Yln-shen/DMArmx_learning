"""lifecycle_manager：按依赖顺序把一组 lifecycle 节点从 unconfigured 带到 active。

为什么自己写而不是用 nav2_lifecycle_manager
-------------------------------------------
* Nav2 那一版强依赖 `bond` / `nav2_util`，本工作区没装，也不想为一个管理器把
  Nav2 整个拖进来；
* 本项目的依赖里混着**非** lifecycle 节点（move_group / ros2_control / usb_camera），
  Nav2 的管理器不认识它们，仍然需要一层 preflight 探针。

所以这里实现它的两个核心：**有序 configure/activate** + **1 Hz 健康轮询**。

状态机
------
    IDLE → PREFLIGHT → WAIT_NODES → ACTIVATING → ACTIVE
                                        └→ FAILED（并回滚已激活的节点）
    ACTIVE → DEGRADED（某个非 terminal 节点掉线；恢复后回到 ACTIVE）
    任意状态 → STOPPING → STOPPED（Ctrl-C / ~/stop / terminal 节点退出）

preflight 里的探针描述的是"不是 lifecycle 的那些依赖"，任何节点激活之前必须先全绿。
条目写成 `kind:name`：

    planning_scene:/get_planning_scene                    # 真调一次，确认能给机器人状态
    action:/arm_controller/follow_joint_trajectory        # action server 在
    topic:/camera_info                                    # 至少来过一帧

线程模型
--------
* main 用 `MultiThreadedExecutor` spin，处理服务/话题回调；
* 一个 worker 线程跑"顺序执行"（要等十几秒的 transition 不能占住 executor）；
* worker 用 `future.done()` 轮询等结果，**不**调用 `spin_until_future_complete`
  ——那会试图把已经在 executor 里的节点再加一次，直接报错。
"""

import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from dm_armx_lifecycle.readiness import ReadinessMonitor, make_probe

# 状态话题：默认 node-relative（~/status），这样同一 launch 里可以有多个管理器
# （例如 vision 一个、mtc 一个），不会互相抢同名话题和同名节点。

_POLL_PERIOD = 0.05          # worker 线程等 future 的轮询周期
_TICK = 0.2                  # preflight / 等节点出现的轮询周期


def _ns(name: str) -> str:
    return name if name.startswith('/') else '/' + name


class LifecycleManager(Node):
    def __init__(self):
        super().__init__('lifecycle_manager')

        self.autostart = bool(self.declare_parameter('autostart', True).value)
        self.startup_timeout = float(self.declare_parameter('startup_timeout', 60.0).value)
        self.transition_timeout = float(self.declare_parameter('transition_timeout', 15.0).value)
        self.health_period = float(self.declare_parameter('health_period', 1.0).value)
        self.shutdown_on_terminal_exit = bool(
            self.declare_parameter('shutdown_on_terminal_exit', False).value)

        self.managed_nodes = self._declare_str_array('managed_nodes')
        self.terminal_nodes = set(self._declare_str_array('terminal_nodes'))
        preflight = self._declare_str_array('preflight')

        self.status_topic = str(self.declare_parameter('status_topic', '~/status').value)

        self._status = ''
        self._status_pub = self.create_publisher(
            String,
            self.status_topic,
            QoSProfile(depth=1,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._set_status('IDLE')

        self.create_service(Trigger, '~/start', self._on_start)
        self.create_service(Trigger, '~/stop', self._on_stop)

        self._change_clients = {}
        self._state_clients = {}
        for name in self.managed_nodes:
            ns = _ns(name)
            self._change_clients[name] = self.create_client(
                ChangeState, f'{ns}/change_state')
            self._state_clients[name] = self.create_client(
                GetState, f'{ns}/get_state')

        self._probes = [make_probe(spec, self) for spec in preflight]
        self._readiness = ReadinessMonitor(self, self._probes) if self._probes else None

        self._worker = None
        self._started = False
        self._stop_requested = threading.Event()
        self._shutdown_done = threading.Event()
        self._degraded = set()
        self._terminal_gone = set()
        self._start_lock = threading.Lock()

        self.get_logger().info(
            f'lifecycle_manager: {len(self.managed_nodes)} 个托管节点 '
            f'({", ".join(self.managed_nodes) or "无"})，'
            f'{len(self._probes)} 项 preflight，autostart={self.autostart}')

    # ---------------- 参数 / 状态 ----------------
    def _declare_str_array(self, name):
        # 注意：YAML 里写 `key: []` 会被 ROS 解析成 NOT_SET 参数（type=0、value=None），
        # 不会退回这里给的默认值，所以必须把 None 当空数组处理。
        value = self.declare_parameter(name, ['']).value
        return [str(v) for v in (value or []) if str(v)]

    @property
    def status(self) -> str:
        return self._status

    @property
    def shutdown_done(self) -> bool:
        return self._shutdown_done.is_set()

    def _set_status(self, status: str):
        if status == self._status:
            return
        self._status = status
        msg = String()
        msg.data = status
        self._status_pub.publish(msg)
        self.get_logger().info(f'状态 → {status}')

    # ---------------- 外部触发 ----------------
    def _on_start(self, _request, response):
        started = self.schedule_start()
        response.success = started
        response.message = 'starting' if started else f'已在运行（{self._status}）'
        return response

    def _on_stop(self, _request, response):
        self.request_stop('~/stop 服务')
        response.success = True
        response.message = 'stopping'
        return response

    def schedule_start(self) -> bool:
        with self._start_lock:
            if self._started:
                return False
            self._started = True
        self._worker = threading.Thread(
            target=self._sequence, name='lifecycle-sequence', daemon=True)
        self._worker.start()
        return True

    def request_stop(self, reason: str):
        if not self._started:
            # 从没启动过：没有要回滚的东西，直接算收工
            self._shutdown_done.set()
            return
        if self._stop_requested.is_set():
            return
        self.get_logger().warning(f'请求停止: {reason}')
        self._stop_requested.set()

    # ---------------- 顺序执行（worker 线程） ----------------
    def _sequence(self):
        try:
            if self._preflight() and self._wait_nodes_present() and self._activate_all():
                self._set_status('ACTIVE')
                self._health_loop()
            else:
                self._set_status('FAILED')
        except Exception as exc:                       # noqa: BLE001 - worker 不能静默死掉
            self.get_logger().error(f'管理器异常: {exc}')
            self._set_status('FAILED')
        finally:
            if self._started:
                if self._status != 'FAILED':
                    self._set_status('STOPPING')
                self._deactivate_all()
                if self._status != 'FAILED':
                    self._set_status('STOPPED')
            self._shutdown_done.set()
            # 序列跑完就收工：失败 -> 退出码 1，正常 stop -> 退出码 0。
            # 进程留着空转只会让人误以为系统还在工作。
            rclpy.try_shutdown()

    def _preflight(self) -> bool:
        if self._readiness is None:
            return True
        self._set_status('PREFLIGHT')
        deadline = time.monotonic() + self.startup_timeout
        while not self._stop_requested.is_set():
            if self._readiness.poll():
                return True
            if time.monotonic() > deadline:
                break
            time.sleep(_TICK)
        if self._stop_requested.is_set():
            return False
        self.get_logger().error(
            f'preflight 超时（{self.startup_timeout:.0f}s），以下依赖没就绪：\n'
            + self._readiness.missing_report())
        return False

    def _wait_nodes_present(self) -> bool:
        self._set_status('WAIT_NODES')
        deadline = time.monotonic() + self.startup_timeout
        pending = list(self.managed_nodes)
        while pending and not self._stop_requested.is_set():
            pending = [n for n in pending
                       if not self._state_clients[n].service_is_ready()]
            if not pending:
                return True
            if time.monotonic() > deadline:
                break
            time.sleep(_TICK)
        if self._stop_requested.is_set():
            return False
        self.get_logger().error(
            '这些节点没出现（get_state 服务不存在）：' + ', '.join(pending))
        return False

    def _activate_all(self) -> bool:
        self._set_status('ACTIVATING')
        total = len(self.managed_nodes)
        for index, name in enumerate(self.managed_nodes, 1):
            if self._stop_requested.is_set():
                return False
            t0 = time.monotonic()
            if not self._transition(name, Transition.TRANSITION_CONFIGURE,
                                    State.PRIMARY_STATE_INACTIVE, 'configure'):
                return False
            t1 = time.monotonic()
            if not self._transition(name, Transition.TRANSITION_ACTIVATE,
                                    State.PRIMARY_STATE_ACTIVE, 'activate'):
                return False
            self.get_logger().info(
                f'[{index}/{total}] {name}: configure {t1 - t0:.2f}s, '
                f'activate {time.monotonic() - t1:.2f}s  OK')
        return True

    def _deactivate_all(self):
        """逆序停止：下游先死，避免它对着已经死掉的上游空转。"""
        for name in reversed(self.managed_nodes):
            state = self._get_state(name, timeout=1.0, ignore_stop=True)
            if state is None:
                continue
            if state == State.PRIMARY_STATE_ACTIVE:
                self._transition(name, Transition.TRANSITION_DEACTIVATE,
                                 State.PRIMARY_STATE_INACTIVE, 'deactivate',
                                 ignore_stop=True)
                state = State.PRIMARY_STATE_INACTIVE
            if state == State.PRIMARY_STATE_INACTIVE:
                self._transition(name, Transition.TRANSITION_CLEANUP,
                                 State.PRIMARY_STATE_UNCONFIGURED, 'cleanup',
                                 ignore_stop=True)

    # ---------------- 健康轮询 ----------------
    def _health_loop(self):
        while not self._stop_requested.wait(self.health_period):
            self._check_health()

    def _check_health(self):
        if self._stop_requested.is_set():
            return
        for name in self.managed_nodes:
            if self._stop_requested.is_set():
                return
            state = self._get_state(name, timeout=1.0)

            if state is None:
                if name in self.terminal_nodes:
                    if name not in self._terminal_gone:
                        self._terminal_gone.add(name)
                        self.get_logger().info(
                            f'{name} 已退出（terminal 节点，视为正常收尾）')
                        if self.shutdown_on_terminal_exit:
                            self._set_status('DONE')
                            self.request_stop(f'{name} 已结束')
                    continue
                self._degrade(name, '进程已退出 / 服务不可达')
                continue

            if state == State.PRIMARY_STATE_ACTIVE or name in self.terminal_nodes:
                if name in self._degraded:
                    self._degraded.discard(name)
                    self.get_logger().info(f'{name} 已恢复 active')
                continue

            self._degrade(name, f'状态 {state}（应为 {State.PRIMARY_STATE_ACTIVE} active）')

        if not self._degraded and self._status == 'DEGRADED':
            self._set_status('ACTIVE')

    def _degrade(self, name: str, reason: str):
        if name in self._degraded:
            return
        self._degraded.add(name)
        self.get_logger().error(f'{name}: {reason}')
        self._set_status('DEGRADED')

    # ---------------- lifecycle 调用 ----------------
    def _transition(self, name, transition_id, goal_state, label, ignore_stop=False) -> bool:
        client = self._change_clients[name]
        if not client.service_is_ready():
            self.get_logger().error(f'{name}: {label} 失败，change_state 服务不可用')
            return False
        request = ChangeState.Request()
        request.transition.id = transition_id
        response = self._call(client, request, self.transition_timeout,
                              ignore_stop=ignore_stop)
        if response is None:
            self.get_logger().error(
                f'{name}: {label} 超时/中断（{self.transition_timeout:.0f}s）')
            return False
        if not response.success:
            self.get_logger().error(f'{name}: {label} 被节点拒绝')
            return False

        # change_state 返回成功不代表状态已经切过去，以 get_state 为准
        deadline = time.monotonic() + self.transition_timeout
        while time.monotonic() < deadline:
            if self._get_state(name, timeout=1.0, ignore_stop=ignore_stop) == goal_state:
                return True
            if self._stop_requested.is_set() and not ignore_stop:
                return False
            time.sleep(_POLL_PERIOD)
        self.get_logger().error(
            f'{name}: {label} 后状态没变成 {goal_state}（当前 {self._get_state(name)}）')
        return False

    def _get_state(self, name, timeout: float = 1.0, ignore_stop: bool = False):
        client = self._state_clients[name]
        if not client.service_is_ready():
            return None
        response = self._call(client, GetState.Request(), timeout,
                              ignore_stop=ignore_stop)
        if response is None:
            return None
        return int(response.current_state.id)

    def _call(self, client, request, timeout: float, ignore_stop: bool = False):
        try:
            future = client.call_async(request)
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().error(f'服务调用失败: {exc}')
            return None

        deadline = time.monotonic() + max(timeout, 0.1)
        while not future.done():
            if not ignore_stop and self._stop_requested.is_set():
                future.cancel()
                return None
            if time.monotonic() > deadline:
                future.cancel()
                return None
            time.sleep(0.01)
        try:
            return future.result()
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().error(f'服务返回异常: {exc}')
            return None


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LifecycleManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    if node.autostart:
        node.schedule_start()

    failed = False
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 逆序停止还要用服务，所以把 executor 继续转着等 worker 收尾
        node.request_stop('进程退出')
        while not node.shutdown_done:
            if not rclpy.ok():
                time.sleep(0.05)
                continue
            try:
                executor.spin_once(timeout_sec=0.05)
            except ExternalShutdownException:
                time.sleep(0.05)
        failed = node.status == 'FAILED'
        node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
    raise SystemExit(1 if failed else 0)


if __name__ == '__main__':
    main()
