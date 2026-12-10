"""启动就绪探测（readiness probe）：用「观测到的状态」代替「等 N 秒」。

为什么不用固定延时
------------------
固定延时的两个方向都是错的：

  * 栈 7 s 就绪 → 白等 23 s；
  * 栈 40 s 才就绪 → 30 s 照样失败，而且日志只说"没目标"，看不出缺哪一环。

依赖关系是「谁需要谁」，不是「谁等多久」。

两种 probe 用法
---------------
1. **显式给类型**（`ServiceProbe(node, name, PickPlace)`）——类型检查在 import 期
   就能暴露笔误，适合代码里已经确定依赖的场合（vision_bridge / orchestrator）。
2. **只给名字**（`make_probe('topic:/camera_info', node)`）——类型从 ROS graph
   反查后动态 import，适合写成配置的场合（lifecycle_manager 的 preflight）。
   已安装的接口包本来就能 import，不需要在 YAML 里抄 `sensor_msgs/msg/CameraInfo`。

两条约定
--------
* probe 单调：一旦就绪就不再回退。启动期只关心"能不能开始"，运行期的短暂抖动
  不该把状态机打回去。
* 探测本身不能把启动卡死：功能性探测有 in-flight 超时，超时就重新发起。

每个 Probe 都有 `name`（进日志/报错）和 `hint`（缺失时告诉人该去看什么）。
"""

from __future__ import annotations

import importlib
import time

from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

_INTERFACE_KINDS = ('msg', 'srv', 'action')


# ---------------- ROS graph 类型反查 ----------------
def import_interface(type_str: str):
    """'sensor_msgs/msg/CameraInfo' → sensor_msgs.msg.CameraInfo"""
    pkg, _, rest = type_str.partition('/')
    kind, _, class_name = rest.partition('/')
    if kind not in _INTERFACE_KINDS or not class_name:
        raise ValueError(f'不是合法的接口类型名: {type_str!r}')
    return getattr(importlib.import_module(f'{pkg}.{kind}'), class_name)


def find_type(entries, name: str):
    """在 (name, [types]) 列表里找 name 对应的第一个类型字符串。"""
    for entry_name, types in entries:
        if entry_name == name:
            for type_str in types:
                if type_str:
                    return type_str
    return None


def resolve_service_type(node: Node, name: str):
    return find_type(node.get_service_names_and_types(), name)


def resolve_topic_type(node: Node, name: str):
    return find_type(node.get_topic_names_and_types(), name)


def resolve_action_type(node: Node, action_name: str):
    """action server 在 ROS graph 里表现为 <action>/_action/send_goal 服务。

    注意：graph 报的类型是**动作生成的内部服务类型**，带 `_SendGoal` 后缀，例如
    `control_msgs/action/FollowJointTrajectory_SendGoal`；动作类型本身要去掉后缀
    （`control_msgs/action/FollowJointTrajectory`），否则 import 会失败。
    """
    type_str = find_type(node.get_service_names_and_types(),
                         f'{action_name}/_action/send_goal')
    if type_str is None:
        return None
    suffix = '_SendGoal'
    if type_str.endswith(suffix):
        return type_str[:-len(suffix)]
    return type_str


# ---------------- Probe 基类 ----------------
class Probe:
    """一个可观测的依赖项。ready() 必须无副作用（或幂等），可以被高频调用。"""

    def __init__(self, node: Node, name: str, hint: str = ''):
        self.node = node
        self.name = name
        self.hint = hint
        self.last_error = ''

    def ready(self) -> bool:  # pragma: no cover - 抽象方法
        raise NotImplementedError


class ServiceProbe(Probe):
    """服务已出现在 ROS graph 里（只看存在，不发起调用）。

    srv_type 传 None 时从 graph 反查类型；查不到就先返回 False，下一轮再试。
    """

    def __init__(self, node: Node, name: str, srv_type=None, hint: str = ''):
        super().__init__(node, name, hint)
        self._srv_type = srv_type
        self._client = None

    def _ensure_client(self) -> bool:
        if self._client is not None:
            return True
        srv_type = self._srv_type
        if srv_type is None:
            type_str = resolve_service_type(self.node, self.name)
            if type_str is None:
                return False
            try:
                srv_type = import_interface(type_str)
            except Exception as exc:                  # noqa: BLE001
                self.last_error = f'类型 {type_str} 无法 import: {exc}'
                return False
            self._srv_type = srv_type
        self._client = self.node.create_client(srv_type, self.name)
        return True

    def ready(self) -> bool:
        return self._ensure_client() and self._client.service_is_ready()


class ActionProbe(Probe):
    """action server 已出现。真正发 goal 是在执行阶段，这里只看 server 在不在。"""

    def __init__(self, node: Node, name: str, action_type=None, hint: str = ''):
        super().__init__(node, name, hint)
        self._action_type = action_type
        self._client = None

    def _ensure_client(self) -> bool:
        if self._client is not None:
            return True
        action_type = self._action_type
        if action_type is None:
            type_str = resolve_action_type(self.node, self.name)
            if type_str is None:
                return False
            try:
                action_type = import_interface(type_str)
            except Exception as exc:                  # noqa: BLE001
                self.last_error = f'类型 {type_str} 无法 import: {exc}'
                return False
            self._action_type = action_type
        self._client = ActionClient(self.node, action_type, self.name)
        return True

    def ready(self) -> bool:
        return self._ensure_client() and self._client.server_is_ready()


class TopicProbe(Probe):
    """话题至少来过一帧。

    QoS 固定用 sensor_data（best_effort）：best_effort 订阅能匹配 reliable 和
    best_effort 两种发布端，不会因为 QoS 不兼容而永远收不到（这是启动探测最
    常见的假阴性来源）。
    """

    def __init__(self, node: Node, name: str, msg_type=None, qos=None, hint: str = ''):
        super().__init__(node, name, hint)
        self._msg_type = msg_type
        self._qos = qos_profile_sensor_data if qos is None else qos
        self._sub = None
        self.seen = False

    def _ensure_sub(self) -> bool:
        if self._sub is not None:
            return True
        msg_type = self._msg_type
        if msg_type is None:
            type_str = resolve_topic_type(self.node, self.name)
            if type_str is None:
                return False
            try:
                msg_type = import_interface(type_str)
            except Exception as exc:                  # noqa: BLE001
                self.last_error = f'类型 {type_str} 无法 import: {exc}'
                return False
            self._msg_type = msg_type
        self._sub = self.node.create_subscription(
            msg_type, self.name, self._on_msg, self._qos)
        return True

    def _on_msg(self, _msg) -> None:
        self.seen = True

    def ready(self) -> bool:
        return self._ensure_sub() and self.seen


class PredicateProbe(Probe):
    """用节点里已有的状态判断（例如"目标帧已收到"由业务回调自己置位）。"""

    def __init__(self, node: Node, name: str, predicate, hint: str = ''):
        super().__init__(node, name, hint)
        self._predicate = predicate

    def ready(self) -> bool:
        return bool(self._predicate())


class FunctionalProbe(Probe):
    """周期性真调一次只读服务：服务"在"不等于依赖"能用"。

    典型例子是 move_group 的 `/get_planning_scene`：服务很早就 advertise 了，
    但它背后的 PlanningSceneMonitor 可能还没开始服务；只判"服务存在"会把
    启动判早了，而 MTC 的 CurrentState 阶段拿不到场景会直接失败（不重试）。

    这里用响应内容判断。探测失败不算错，下一轮重发；有 in-flight 超时，
    避免一次丢包把启动拖到总超时。
    """

    def __init__(self, node: Node, name: str, srv_type, make_request, validate,
                 hint: str = '', retry_period: float = 0.5,
                 inflight_timeout: float = 5.0):
        super().__init__(node, name, hint)
        self.client = node.create_client(srv_type, name)
        self._make_request = make_request
        self._validate = validate
        self._retry_period = retry_period
        self._inflight_timeout = inflight_timeout
        self._last_attempt = -1e9
        self._inflight_since = None
        self._ok = False

    def ready(self) -> bool:
        if self._ok:
            return True

        now = time.monotonic()
        if self._inflight_since is not None:
            if now - self._inflight_since < self._inflight_timeout:
                return False
            self._inflight_since = None
            self.last_error = '探测请求超时（服务无响应）'

        if not self.client.service_is_ready():
            return False
        if now - self._last_attempt < self._retry_period:
            return False

        self._last_attempt = now
        self._inflight_since = now
        self.client.call_async(self._make_request()).add_done_callback(self._on_result)
        return False

    def _on_result(self, future) -> None:
        self._inflight_since = None
        try:
            response = future.result()
        except Exception as exc:                      # noqa: BLE001 - 探测不吞掉原因
            self.last_error = f'调用失败: {exc}'
            return
        ok, reason = self._validate(response)
        self._ok = bool(ok)
        self.last_error = '' if ok else reason


# ---------------- 配置驱动的探测工厂 ----------------
def make_probe(spec: str, node: Node) -> Probe:
    """把 `kind:name` 形式的配置条目变成 Probe。

    kind 取值：
      service          服务存在即可
      action           action server 存在即可
      topic            至少收到一帧
      planning_scene   真调一次 GetPlanningScene，确认 move_group 能给出机器人状态
    """
    kind, _, name = spec.partition(':')
    kind = kind.strip()
    name = name.strip()
    if not name:
        raise ValueError(f'preflight 条目格式应为 "kind:name"，收到: {spec!r}')

    if kind == 'service':
        return ServiceProbe(node, name, hint='服务不存在')
    if kind == 'action':
        return ActionProbe(node, name, hint='action server 不存在')
    if kind == 'topic':
        return TopicProbe(node, name, hint='话题没有数据')
    if kind == 'planning_scene':
        from dm_armx_lifecycle.moveit_probe import make_planning_scene_probe
        return make_planning_scene_probe(node, name)
    raise ValueError(f'未知的 preflight 类型 {kind!r}（{spec}）')


class ReadinessMonitor:
    """轮询一组 Probe，记录每个依赖的就绪耗时。

    由调用方按自己的节拍调 `poll()`（不和 rclpy 定时器耦合，方便单测）。
    """

    def __init__(self, node: Node, probes):
        self.node = node
        self.probes = list(probes)
        self.t0 = time.monotonic()
        self.ready_at = {}          # probe.name -> 相对 t0 的秒数
        self._last_missing = None
        self._finished = False

    @property
    def elapsed(self) -> float:
        return time.monotonic() - self.t0

    def poll(self) -> bool:
        """刷新所有 probe；全就绪返回 True（此后恒 True）。"""
        if self._finished:
            return True

        missing = []
        for probe in self.probes:
            if probe.name in self.ready_at:
                continue
            try:
                ok = probe.ready()
            except Exception as exc:                  # noqa: BLE001 - 单个探测异常不应拖死启动
                probe.last_error = f'探测异常: {exc}'
                ok = False
            if ok:
                dt = self.elapsed
                self.ready_at[probe.name] = dt
                self.node.get_logger().info(f'[就绪 +{dt:5.2f}s] {probe.name}')
            else:
                missing.append(probe)

        if not missing:
            self._finished = True
            self.node.get_logger().info(f'依赖全部就绪，共等 {self.elapsed:.1f}s')
            return True

        # 只在"缺失集合"变化时打一行，避免 5 Hz 刷屏
        names = [p.name for p in missing]
        if names != self._last_missing:
            self._last_missing = names
            self.node.get_logger().info('等待依赖: ' + ', '.join(names))
        return False

    def missing_report(self) -> str:
        """超时报错用：逐条列出没就绪的项 + 该去查什么。"""
        lines = []
        for probe in self.probes:
            if probe.name in self.ready_at:
                continue
            line = f'  - {probe.name}'
            if probe.hint:
                line += f'  ← {probe.hint}'
            if probe.last_error:
                line += f'  [{probe.last_error}]'
            lines.append(line)
        return '\n'.join(lines) if lines else '  （无）'
