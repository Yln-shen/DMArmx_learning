# lifecycle 运维 runbook

> 2026-12-10 起，视觉抓取链路的 5 个节点是 **lifecycle 节点**，由一个
> `lifecycle_manager`（`dm_armx_lifecycle` 包）按依赖顺序拉起。
> 本文是"它现在是什么状态 / 卡住了怎么办 / 怎么加一个新节点"的操作手册。

## 0. 一句话架构

```
launch 文件：只决定"谁和谁一起跑、谁挂了怎么办"
lifecycle_manager：决定"谁先启动、谁可以开始干活"
节点自己：on_configure 分配资源（建发布端/客户端），on_activate 才开始收发数据
```

启动顺序 = `manager_params.yaml` 里 `managed_nodes` 的顺序：

```
detector → vision_bridge → gripper_grasp_server → mtc_tutorial → pick_place_orchestrator
```

`preflight` 里列的是**不是 lifecycle 的依赖**，任何节点激活前必须先全绿：
`/get_planning_scene`、两个控制器 action、`/joint_states`、`/camera_info`。

## 1. 三个状态出口（先看哪个）

| 想知道什么 | 命令 | 说明 |
|---|---|---|
| 整个管理器到哪一步了 | `ros2 topic echo /lifecycle_manager/status --once --qos-reliability reliable --qos-durability transient_local` | `PREFLIGHT / WAIT_NODES / ACTIVATING / ACTIVE / DEGRADED / DONE / FAILED / STOPPED` |
| 某个节点是什么状态 | `ros2 lifecycle get /vision_bridge` | `unconfigured [1] / inactive [2] / active [3] / finalized [4]` |
| 抓取任务到哪一步了 | `ros2 topic echo /pick_place/state` | `WAIT_TARGET / DISPATCHED / DONE / FAILED`，latched |

管理器名字不同，状态话题也不同：

| launch | 管理器节点 | 状态话题 |
|---|---|---|
| `pick_place_full.launch.py` | `/lifecycle_manager` | `/lifecycle_manager/status` |
| `arm_viz.launch.py` / `vision_only.launch.py` | `/lifecycle_manager_vision` | `/lifecycle_manager_vision/status` |
| `pick_place_demo.launch.py` | `/lifecycle_manager_mtc` | `/lifecycle_manager_mtc/status` |
| `grasp_once.launch.py` | `/lifecycle_manager_once` | `/lifecycle_manager_once/status` |

## 2. 常用命令

```bash
# —— 查看 ——
ros2 node list | grep -E 'detector|vision_bridge|gripper|mtc|lifecycle'
ros2 lifecycle get /detector
ros2 lifecycle list /detector          # 当前可用的 transition
ros2 service list | grep change_state

# —— 手动走一遍（不经管理器，排查用）——
ros2 lifecycle set /vision_bridge configure
ros2 lifecycle set /vision_bridge activate
ros2 lifecycle set /vision_bridge deactivate
ros2 lifecycle set /vision_bridge cleanup

# —— 管理器的两个开关 ——
ros2 service call /lifecycle_manager/stop std_srvs/srv/Trigger    # 逆序 deactivate→cleanup 后退出
ros2 service call /lifecycle_manager/start std_srvs/srv/Trigger   # 已配 autostart:=false 时手动启动

# —— 只起视觉链路（臂栈已单独起时用），不要用 arm_viz ——
ros2 launch dm_armx_visual_grasp vision_only.launch.py
```

## 3. 故障排查

| 现象 | 先看什么 | 处理 |
|---|---|---|
| 卡在 `PREFLIGHT` | 日志里 `等待依赖: ...` 那行；`ros2 topic hz /camera_info`、`ros2 action list`、`ros2 service list \| grep get_planning_scene` | 缺哪个起哪个。相机没出图时 detector 永远不会被激活，preflight 也就永远不过 |
| 卡在 `WAIT_NODES` | 日志 `这些节点没出现（get_state 服务不存在）：...` | 节点没起或名字写错。注意 detector 的**节点名是 `detector`**（不是可执行文件名 `cube_detector_node`） |
| `ACTIVATING` 里某一步 `超时/被节点拒绝` | 该节点自己的日志；`ros2 lifecycle get /<node>` | 节点 `on_activate` 里做了阻塞动作（开设备、加载插件）或返回了 FAILURE |
| 状态变 `DEGRADED` | 日志 `xxx: 进程已退出 / 服务不可达` 或 `状态 N（应为 3 active）` | 有节点崩了。管理器不会自动重启它，排查后重起整条 launch 或手动 configure/activate |
| 状态变 `FAILED`（退出码 1） | 日志最后 20 行：preflight 超时报告或失败的那一步 | 修复缺项；`startup_timeout` 不够就调大 |
| `deactivate` 被拒绝 | 日志 `任务执行中，拒绝 deactivate` / `还有 N 个夹爪 goal 在执行` | 这是设计：执行中不允许被停。等它跑完或先 cancel 当前 goal |
| 编排器退出后整栈还在 | 正常（`shutdown_on_finish:=false`） | 想抓完收工就用 `shutdown_on_finish:=true` |
| 抓完想再抓一次 | — | `ros2 launch dm_armx_visual_grasp grasp_once.launch.py` |

## 4. 加一个新的 lifecycle 节点

### 4.1 节点侧

Python（`rclpy.lifecycle.LifecycleNode`）：

```python
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn

class MyNode(LifecycleNode):
    def __init__(self):
        super().__init__('my_node')
        self.declare_parameter(...)          # 参数在 __init__ 声明，configure 前也可见

    def on_configure(self, _state):          # 建发布端 / 客户端（不消费数据）
        self._pub = self.create_publisher(...)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, _state):           # 才建订阅、才起定时器
        self._sub = self.create_subscription(...)
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, _state):
        self.destroy_subscription(self._sub)
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, _state):            # 销毁发布端
        self.destroy_publisher(self._pub)
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, _state):
        return TransitionCallbackReturn.SUCCESS
```

C++（`rclcpp_lifecycle::LifecycleNode`）：

```cpp
class MyNode : public rclcpp_lifecycle::LifecycleNode {
public:
  using CallbackReturn =
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  // ... 同上
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MyNode>();
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node->get_node_base_interface());   // ⚠️ 见 §5.1，不能 rclcpp::spin(node)
  ex.spin();
  rclcpp::shutdown();
}
```

### 4.2 管理器侧

在 `src/dm_armx_lifecycle/config/manager_params.yaml` 的 `managed_nodes` 里按依赖顺序插入，
把它的上游依赖（如果不是 lifecycle）写进 `preflight`：

```yaml
managed_nodes: [detector, vision_bridge, my_node, ...]
preflight:
  - topic:/my_input          # 至少一帧
  - service:/my_service      # 服务存在
  - action:/my_action        # action server 存在
  - planning_scene:/get_planning_scene   # 真调一次，确认能给机器人状态
```

launch 里用 `launch_ros.actions.LifecycleNode` 起它（manager 靠 `/<node>/change_state`
服务工作，节点名必须和 `managed_nodes` 一致）。

## 5. 已知约束（踩过的坑，别再踩）

### 5.1 `rclcpp_lifecycle::LifecycleNode` 不是 `rclcpp::Node` 的子类

这个 ROS 2 发行版里它是独立的 node-like 类：

```cpp
class LifecycleNode : public node_interfaces::LifecycleNodeInterface,
                      public std::enable_shared_from_this<LifecycleNode>
```

后果：
* 不能 `rclcpp::spin(node)`，要 `executor.add_node(node->get_node_base_interface())`；
* 不能传给要 `rclcpp::Node::SharedPtr` 的 API —— 典型就是 **MoveIt Task Constructor 的
  `Task::loadRobotModel()` 和 `PipelinePlanner()` 都硬编码要 `rclcpp::Node`**，所以
  `mtc_tutorial` 用的是"门面"方案：进程里两个节点
  * `mtc_node`（普通 Node，MTC 本体 + `/pick_place/run`）
  * `mtc_tutorial`（LifecycleNode，只做状态门面，被管理器托管）
  见 `src/dm_armx_commander/src/mtc_tutorial.cpp` 注释。
* `rclcpp_action::create_server/client` 是 `template<typename NodeT>` 的，只要求
  `get_node_*_interface()`，所以夹爪/轨迹的 action 在 lifecycle 节点里可以直接用。

### 5.2 `[]` 空数组参数

* YAML 里写 `key: []` → ROS 把它解析成 `NOT_SET`（type=0、value=None），**不会**退回代码里的默认值；
* launch 的 `parameters=[{... 'key': []}]` → 直接抛
  `Expected 'value' to be one of [...], but got '()' of type tuple`。

所以：管理器代码把 `None` 当空数组处理；launch 里不要传空数组（省略该键）。

### 5.3 状态话题是 latched

`/lifecycle_manager/status`、`/pick_place/state` 都是 `TRANSIENT_LOCAL`。
`ros2 topic echo` 默认是 volatile 订阅，**读不到已经发布过的消息**，要加：

```bash
--qos-reliability reliable --qos-durability transient_local
```

### 5.4 一个进程里两个节点时不要用 launch 的 `name=`

`mtc_tutorial` 进程里有 `mtc_node` + `mtc_tutorial` 两个节点。
launch 里给这个 Node 传 `name=` 会生成 `__node:=...` 重映射，把两个节点改成同名。
`pick_place_nodes.launch.py` 里因此**故意不写 name**。

### 5.5 多个管理器

管理器状态话题和服务是 node-relative（`~/status`、`~/start`、`~/stop`），所以同一
launch 里可以有多个管理器，只要它们托管的节点集合不重叠、节点名不重复。
`pick_place_full` 只用一个；`arm_viz` / `pick_place_demo` / `grasp_once` 各自一个小管理器。

## 6. 回滚到"无 lifecycle"

本次改造前的入口已经删除（`visual_pick_place.launch.py`、旧的编排器就绪门）。
真要回滚：`git revert` 到 `Phase 0` 之前的提交即可；每个 Phase 是独立 commit。
