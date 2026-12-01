# MTC 抓取 Runbook（DM_Armx pick & place）

> **状态**：2026-11-21 计划确认版。**代码还没动**，本文是实施蓝图。
> 第一版只做「规划 + RViz 里看树」，不执行；执行留到 M5。
>
> 关联：`SRDF命名状态_runbook.md`（home/ready/place 的来源）、`手眼标定_runbook.md`（后续视觉）。

一句话：把 `src/dm_armx_commander/src/mtc_tutorial.cpp` 里的 panda 例程改成 DM_Armx，
MTC 只负责**臂的轨迹**，夹爪力控走**独立 Action**，第一版方块坐标写死、只规划不执行。

---

## 0. 已确认的决策

| # | 决策 | 值 / 结论 |
|---|---|---|
| 1 | 方块中心（base_link） | `(-0.044, -0.318, 0.118)` m，边长 0.03 m（底面 ≈ z 0.103） |
| 2 | 桌面 collision box | **不建**（下降时可能穿桌不报警，第一版接受） |
| 3 | 夹爪接口 | 新增 `GripperGrasp.action`（Action，不走 service/topic 裸调） |
| 4 | place 落点 | `FK(place)` 的**位姿**，Cartesian 直线下降（不保证关节值 = place） |
| 5 | 抓取后 attach | attach 到 SRDF 的 end-effector 名 **`gripper`** |
| 6 | 规划/执行分离 | 臂的轨迹全由 MTC 规划；夹爪只在执行期被 MTC 触发一次 Action |
| 7 | 第一版范围 | 写死坐标、只规划、不 execute；相机系→base 的转换放第二版 |

### 0.1 已核对的事实（避免返工）

- SRDF：`arm`(joint1..6) / `gripper`(end_joint,finger_left,finger_right)，命名状态 `home`/`ready`/`place`，
  夹爪 `gripper_open`(0.05) / `gripper_closed`(0.0)，`end_effector name="gripper" parent_link="link6"`。
- `end_link` 相对 `link6`：`xyz=(0,0,0.15539)`，`rpy=(0,-90°,180°)`。
- `finger_left` 沿 `end_link` 的 **+Y** 移动，行程 0~0.05 m；`finger_right` mimic，multiplier = −1。
  所以「两指中心」在 y=0，两指垫面在 `end_link` 的 **+X 端**。
- URDF joint1 限位 2026-11-15 已放宽到 **±2.95**，`place` 的 joint1 = −2.88586 **合法**
  （`PROJECT_STATUS.md` 里还写着 ±2.8，已过期，别照那个判断）。
- `joint_limits.yaml`：max_velocity 0.5 rad/s + `default_velocity_scaling_factor: 0.1`。
  ⚠️ **MTC 的 solver 不会自动读这个 scaling**，每个 stage 必须显式 `setVelocityScalingFactor(0.1)`。
- 夹爪有两条通道：`/gripper_controller/follow_joint_trajectory`（JTC 位置）+
  `/gripper_force_controller/commands`（Float64MultiArray，单位 N）。
- `log/handeye/tcp.json` 的 `t_tip_tool` 是**笔尖**那次的 TCP，不能直接当两指中心用。

---

## 1. 任务树（15 个 stage）

```
Task "dm_armx pick&place"
  group=arm   eef=gripper   ik_frame=end_link (+ TCP 偏移)
```

| # | stage | 类型 | 目标 | 求解器 |
|---|---|---|---|---|
| 1 | `current` | `CurrentState` | — | — |
| 2 | `home` | `MoveTo` | arm named `home` | PipelinePlanner |
| 3 | `ready` | `MoveTo` | arm named `ready` | PipelinePlanner |
| 4 | `pre-grasp` | `MoveTo` | TCP 位姿 = 方块中心 +Z 0.10（朝下） | PipelinePlanner |
| 5 | `descend` | `MoveTo` | TCP 位姿 = 方块中心（朝下） | **CartesianPath** step 0.005 |
| 6 | `close` | **GripperGrasp**（自定义） | 力 10 N，目标 0.0 | 规划期透传 |
| 7 | `attach` | `ModifyPlanningScene` | attach 方块 → `gripper` | — |
| 8 | `lift` | `MoveTo` | TCP +Z 0.10 | **CartesianPath** |
| 9 | `pre-place` | `MoveTo` | FK(`place`) +Z 0.10 | PipelinePlanner |
| 10 | `place` | `MoveTo` | FK(`place`) | **CartesianPath** |
| 11 | `open` | **GripperGrasp** | 目标 0.05 | 规划期透传 |
| 12 | `detach` | `ModifyPlanningScene` | detach 方块 | — |
| 13 | `retreat` | `MoveTo` | TCP +Z 0.10 | **CartesianPath** |
| 14 | `ready (return)` | `MoveTo` | arm named `ready` | PipelinePlanner |
| 15 | `home (return)` | `MoveTo` | arm named `home` | PipelinePlanner |

> 实现里还多一个辅助 stage：`allow cube collisions`（`ModifyPlanningScene`，放开夹爪三 link ↔ 方块），
> 放在 `ready` 之后、`pre-grasp` 之前，所以实际是 **16 个 stage**。

规划完只 `introspection().publishSolution(*task.solutions().front())`，
**删掉 `task_.execute()`**（M1~M4 阶段）。`task.plan(5)` 保留 5 个解。

### 1.1 抓取姿态怎么给（M2 已实测修正）

- 目标点：两指中心（TCP）落在方块中心 → 抓取时两指在方块两侧。
- 姿态：**让 link6 的 +Z 轴朝世界 −Z**（工具轴朝下）→ `R = Ry(180°)`，
  再绕世界 Z 转 `GRASP_YAW = 90°` 调整两指开口朝向。
  ⚠️ 不是"end_link +X 朝下"：`end_link` 相对 `link6` 有 `rpy=(0,-90°,180°)`，
  按 end_link 的轴写会得到完全不同的手腕朝向，实测全部无解。

### 1.2 ik_frame 与 TCP 偏移（M2 踩坑，必须这样写）

```cpp
// ik_frame 必须是 SRDF 组 arm 的 tip link = link6
const auto& hand_frame = "link6";
task.setProperty("ik_frame", hand_frame);

// link6 → 两指中心：end_joint 0.15539 + 指尖 0.010 = 0.16539，沿 link6 +Z
stage->setIKFrame(IK_TCP_OFFSET /* (0,0,0.16539) */, "link6");
```

**为什么不能写 `end_link`**：KDL 插件只对 SRDF 组配置的 tip link（= `link6`）求解，
传 `end_link` 会一律返回 `-31 NO_IK_SOLUTION`（已用 `/compute_ik` 反复验证）。
所以偏移要从 `link6` 一路量到两指中心。

**为什么抬高只能 0.05**：顶抓（工具朝下）在 `(x=-0.044,y=-0.318)` 处的可达高度上限约 **z≈0.17**，
实测 z=0.20 及以上全无解。原来的 `approach_height=0.10`（z=0.218）直接超出工作空间，
表现就是 `GOAL_STATE_INVALID` + OMPL "Unable to sample any valid states for goal tree"。
现在 `APPROACH_H = 0.05`（z=0.168），规划通过。

顶抓可达包络（Ry180，`/compute_ik` 实测，T=可解）：

```
          y=-.30 -.25 -.20 -.15 -.10
  z=0.200   .     .     .     .     .
  z=0.180   T     T     T     .     .
  z=0.160   T     T     T     T     .
  z=0.118   T     T     T     T     T
```

⚠️ 这条限制对 M3 同样成立：**抬起（lift）也不能 0.10**，否则同样越界。

---

## 2. 参数（新建 `src/dm_armx_config/config/mtc_params.yaml`）

```yaml
mtc_node:
  ros__parameters:
    base_frame: base_link
    arm_group: arm
    eef_group: gripper
    ik_frame: link6                 # 必须是 SRDF 组 arm 的 tip（KDL 限制）
    tcp: [0.0, 0.0, 0.16539]        # link6 → 两指中心（沿 link6 +Z）
    cube_xyz: [-0.044, -0.318, 0.118]
    cube_size: 0.03
    grasp_yaw: 1.5708               # Ry180 之后再绕 Z 转 90°（工具轴朝下）
    approach_height: 0.05           # ⚠️ 0.10 超出工作空间（该点顶抓最高 z≈0.17）
    lift_height: 0.05               # ⚠️ 同上，M3 别写 0.10
    grasp_force_n: 10.0
    gripper_open: 0.05
    gripper_close: 0.0
    velocity_scaling: 0.1
    max_solutions: 5
    execute: false                  # M5 才置 true
```

> 目录注意：包名是 `dm_armx_config`（`src/dm_armx_config`），yaml 放这里能被
> `$(find-pkg-share dm_armx_config)/config/...` 找到。

---

## 3. 夹爪专用接口

### 3.1 `dm_armx_interfaces/action/GripperGrasp.action`

```
# goal
float32 force_n        # 夹紧力上限（N），抓取用 10.0
float32 target_pos     # finger_left 目标位置，0.0=闭合 / 0.05=全开
float32 timeout_s      # 超时，默认 5.0
---
# result
bool success
float32 final_pos
string message
---
# feedback
float32 current_pos
float32 stalled_time
```

### 3.2 `gripper_grasp_server`（放 `dm_armx_commander`，不新开包）

1. 先把 `force_n` 发到 `/gripper_force_controller/commands`（Float64MultiArray，N）
2. 再发 `/gripper_controller/follow_joint_trajectory` 到 `target_pos`
3. 同时订阅 `/joint_states` 的 `finger_left`，判成功：
   - `|pos − target| < 0.002` → 空载到位，成功
   - 或 `|dpos/dt| < 0.002 m/s` 持续 0.3 s → **夹到东西停住**，成功（这是带载的**正常**情况）
4. 判成功后立刻 cancel 掉 JTC goal，避免它等 `goal_time: 5.0` 后报 abort

⚠️ 关键：夹 30 mm 方块时两指只能合到 ~0.015（两指间距 30 mm），离目标 0.0 差 15 mm，
`gripper_controller` 的 `goal: 0.01` 容差必然超 → **JTC 会 abort**。
所以"闭合"必须靠上面的 stall 判定接管，不能指望 JTC 返回 SUCCEEDED。

### 3.3 一条 task + 自定义 GripperGrasp stage + 自研执行器（采用）

MTC 0.2.0 的 `Stage` **没有** `execute()` 虚函数（`nm -C libmoveit_task_constructor_core.so | grep Stage::execute` = 0），
`Task::execute()` 只是把整条解发给 move_group 的 `ExecuteTaskSolution` 回放轨迹。所以"stage 在执行期调 action"必须自己补一个执行器。

采用的方案（`mtc_tutorial.cpp`）：

1. **`class GripperGrasp : public mtc::PropagatingEitherWay`**
   - `computeForward/computeBackward`：`InterfaceState(from.scene())` 原样透传，`SubTrajectory()` 空轨迹
   - `setCostTerm(cost::Constant(0))`，规划期代价恒为 0，不会影响选解
   - `bool execute() const`：发 `GripperGrasp` action goal → **阻塞等 result**（server 内部自己判"到位/夹稳"）
2. **`MTCTaskNode::executeChain(solution)`**（自研执行器）
   - 顶层是容器的 `SolutionSequence` → 递归展开（含 `WrappedSolution`）成叶子 stage 序列
   - `creator()` 是 `GripperGrasp` → 调 `g->execute()`
   - 是 `SubTrajectory` 且有轨迹 → `getRobotTrajectoryMsg()` 后发 move_group 的 `/execute_trajectory`
   - 任一段失败即中止，打印是哪一段
3. **`execute` 参数**（`pick_place_demo.launch.py` 的 launch arg，默认 false）
   - `false`：只规划 + 发布解（RViz 看树）
   - `true`：才走 `executeChain()` 驱动真机

实测（2026-11-21，假环境无控制器）：

```
execute=true：开始按 stage 顺序执行（真机会动）
执行计划展开为 16 段
执行 [current]（无轨迹，跳过）
执行 [home]（37 个轨迹点）
stage [home] 执行失败，停止      ← 假环境没有 controller，预期
```

说明展开顺序、stage 分发、失败中止都对；真实控制器在时这一段会正常走完。

⚠️ 注意：我们绕过了 MTC 自带的 `ExecuteTaskSolution`，所以**规划场景里的 attach/detach 只影响规划**，
执行时 move_group 不会知道方块被"粘"在夹爪上（轨迹是关节空间的，不影响执行；只是 RViz 里方块不会跟着动）。

---

## 4. 逐文件改动清单

| 文件 | 改什么 | 量 |
|---|---|---|
| `src/dm_armx_commander/src/mtc_tutorial.cpp` | `"""` → `//`（原文保留）；取消 `setupPlanningScene()` 注释并改成读参数（只加方块，不加桌面）；`panda_arm/hand/panda_hand` → `arm/gripper/end_link`；删掉 `open hand` 那段；按 §1 组 15 个 stage；参数化；删 `execute()` | ~200 行 |
| `src/dm_armx_commander/src/gripper_grasp_stage.cpp/.hpp` | 自定义 stage（§3.3） | ~90 行 |
| `src/dm_armx_commander/src/gripper_grasp_server.cpp` | 夹爪 action server（§3.2） | ~150 行 |
| `src/dm_armx_commander/CMakeLists.txt` | 补 `moveit_task_constructor_core::moveit_task_constructor_core_stages`、`tf2_eigen`、`rclcpp_action`、新源文件 | ~10 行 |
| `src/dm_armx_commander/package.xml` | 同上依赖 | ~4 行 |
| `src/dm_armx_interfaces/action/GripperGrasp.action` + 两个构建文件 | rosidl action 生成 | 新文件 |
| `src/dm_armx_bringup/launch/pick_place_demo.launch.py` | `MoveItConfigsBuilder("DM_Armx", package_name="dm_armx_config")`；节点 → `dm_armx_commander/mtc_tutorial`；挂 `mtc_params.yaml` | ~6 行 |
| `src/dm_armx_config/config/mtc_params.yaml` | §2 | 新文件 |
| `DM_Armx.srdf` | **不动** | — |

⚠️ CMake 陷阱：只链 `moveit_task_constructor_core` 会在链接期报
`undefined reference to stages::CurrentState::CurrentState(...)` —— 内建 stage 的符号在
`libmoveit_task_constructor_core_stages.so` 里，必须再链 `...core_stages` 这个 target。

---

## 5. 里程碑与验收

| 里程碑 | 内容 | 验收标准 |
|---|---|---|
| **M1** | 改注释 + 补 CMake 两个 target + 换 group 名；树里先只放 `current`/`home`/`ready` | `colcon build --packages-select dm_armx_interfaces dm_armx_commander` 通过；跑起来打印 3 个 stage，节点不崩 |
| **M2** ✅ | 加 `pre-grasp`/`descend`（固定方块坐标）+ 放开夹爪↔方块碰撞 | 已完成：headless 下 `Task planning succeeded, 1 solution(s)`（6 个 stage）。见 §8 实测记录 |
| **M3** ✅ | 补全整棵树（夹爪开合先用空的 `ModifyPlanningScene` 占位），含 attach/detach | 已完成：16 个 stage，`Task planning succeeded, 1 solution(s)`；FK(`place`) = (-0.408,-0.119,0.056)。见 §9 |
| **M4** | 写 action server + 自定义 stage | 空载 `0.05 → 0.0 → 0.05`、10 N；action 返回 success，日志有 `final_pos`；夹 3 cm 方块时能靠 stall 判定成功 |
| **M5** | 假硬件跑一遍执行 → 真机低速点 Exec | 真机：bringup 起全套，`execute: true`、缩放到 0.1 |

### 5.1 命令

```bash
cd /home/ylnn/DMArmx_learning
pixi shell

# 构建（install 是复制安装，改 C++/xacro 必须重新 build）
colcon build --packages-select dm_armx_interfaces dm_armx_commander

# 终端 1：臂 + move_group + rviz（真机）
ros2 launch dm_armx_bringup dm_armx.launch.xml

# 终端 2：MTC 节点（只规划，不执行）
ros2 launch dm_armx_bringup pick_place_demo.launch.py

# 另开终端看规划结果
ros2 topic list | grep task
```

⚠️ `pick_place_demo.launch.py` **只起 MTC 节点**，不起 move_group；必须先有 bringup。

---

## 6. 风险与坑

| 风险 | 说明 / 对策 |
|---|---|
| TCP 偏移错 | 1 cm 就抓空/撞桌。M2 必须在 RViz 里核对，必要时用四点法重测 |
| 抓取姿态轴取错 | 若发现夹爪横着下去，把 `Ry(90°)` 换成 `Ry(-90°)` 或补 Rz |
| JTC 闭合必 abort | 靠 stall 判定 + 主动 cancel，别等 `goal_time` |
| velocity scaling | 每个 stage 显式 0.1，否则真机跟不上 |
| 方块穿桌 | 没建桌面 collision；需要时再加 box（`setupPlanningScene()` 里一行） |
| `PROJECT_STATUS.md` 过期 | joint1 限位已 ±2.95，别再按 ±2.8 判断 |
| 相机遮挡 | 第一版不涉及；抓取时相机可能看不到方块，第二版要"先看后动" |

---

## 7. 第二版（本节只记录，不做）

1. `detector` 放开 `/detector/cube_info`（相机系 x,y,z,rpy）
2. TF `camera_link → base_link`（已有 `T_base_cam`）转成 base 系
3. yaw 对齐：按 rpy 的 yaw 绕世界 Z 转夹爪，让两指面平行方块边
4. `pick_place_demo.launch.py` 加 `execute: true`，串起检测→规划→执行→检测

---

## 8. M2 实测记录（2026-11-21）

跑法：`ros2 launch dm_armx_config move_group.launch.py` + 一个 `/joint_states` 发布器（发 ready 姿态）
+ `ros2 launch dm_armx_bringup pick_place_demo.launch.py`，全程 headless，只看规划。

结果：

```
[mtc_tutorial]: task stages: 6
[mtc_tutorial]: Task planning succeeded, 1 solution(s)
```

6 个 stage = `current → home → ready → allow cube collisions → pre-grasp → descend`。

### 8.1 这一轮改了什么

| 项 | 原计划 | 实测后的值 | 原因 |
|---|---|---|---|
| `ik_frame` | `end_link` | **`link6`** | KDL 只对组的 tip link 求解，`end_link` 一律 -31 |
| TCP 偏移 | `(0.010,0,0)` @ end_link | **`(0,0,0.16539)` @ link6** | 0.15539(end_joint)+0.010(指尖) |
| 抓取姿态 | `Ry(+90°)`（end_link +X 朝下） | **`Rz(90°)·Ry(180°)`**（link6 +Z 朝下） | 前者手腕朝向错，全无解 |
| `approach_height` | 0.10 | **0.05** | 该点顶抓最高 z≈0.17，0.218 越界 |
| 夹爪↔方块碰撞 | 未处理 | `ModifyPlanningScene::allowCollisions(3 个 link, cube, true)` | 3cm 方块 vs 3cm 指距，必然"接触" |
| `kinematics_solver_timeout` | 0.005 | **0.2**（attempts 8） | 5ms 内 KDL 常解不出来 |

### 8.2 排查用的临时脚本（已删，方法留档）

- `/compute_ik` + `ik_link_name` 定位"哪个 link 在求解"
- `/compute_fk` 反查 link5/link6/end_link 的实际位置，确认几何
- `/check_state_validity` 打印 `contact_body_1/2`，直接看到是谁和方块撞
- 扫 yaw / 扫 tilt / 扫 (x,y,z) 网格，画出可达包络（§1.2 那张表）

### 8.3 还没验的

- RViz 里 TCP 点是否正好落在两指垫面正中（**要人眼看**，headless 只保证"能规划"）
- 真机上 `ready → pre-grasp` 的接近方向是否扫到东西（方块周围没有建桌面/障碍物）

---

## 9. M3 实测记录（2026-11-21）

stage 数 **16**：`current → home → ready → allow cube collisions → pre-grasp → descend →
close(占位) → attach → lift → pre-place → place → open(占位) → detach → retreat →
ready(return) → home(return)`

```
[mtc_tutorial]: place TCP: (-0.408, -0.119, 0.056) in base_link
[mtc_tutorial]: task stages: 16
[mtc_tutorial]: Task planning succeeded, 1 solution(s)
```

`place` 的 TCP 是运行时用 `RobotState::setToDefaultValues(arm, "place")` + FK 算的，
和 `SRDF命名状态_runbook.md` 里记的 (-0.409, -0.120, 0.055) 只差 1 mm —— 说明 FK 链路是对的。

### 9.1 这一轮踩的坑

| 坑 | 现象 | 解法 |
|---|---|---|
| `attachObject("cube", "gripper")` | `Unable to attach a body to link 'gripper' (link not found)`，随后 `Attached body 'cube' not found` | 第二个参数要 **link 名**，不是 SRDF 的 ee 名。用 `link6`（SRDF 里 `end_effector parent_link="link6"`） |
| `lift` 高度 | 沿用 0.10 会像 M2 一样越界 | 改 `LIFT_H = 0.04`（z=0.158） |
| 空 `ModifyPlanningScene` 占位 | —— | 空 diff 只透传状态、不产生轨迹，正好当 M4 之前的占位 |

### 9.2 ⚠️ 待确认：place 比桌面低 6 cm

- 方块中心 z=0.118（边长 3 cm ⇒ 底面 0.103）
- `place` 的 TCP z=**0.056** ⇒ 把方块放过去，方块中心会落到 0.056、底面 0.041

也就是说 **place 比方块原来坐着的位置低了约 6.2 cm**。如果桌面真在 z≈0.10，这一步会把方块压进桌面。
两种可能：① 方块实际不在 z=0.118；② 桌面/`place` 位姿和想象的不一样。
**M5 真机执行前必须确认这一点**，否则会撞桌。

---

## 10. M4 实测记录（2026-11-21）

### 10.1 已完成

- `dm_armx_interfaces/action/GripperGrasp.action`（force_n / target_pos / timeout_s + 反馈）
- `dm_armx_commander/src/gripper_grasp_server.cpp`：
  设力 → 发 JTC goal → 同时盯 `/joint_states`，用「到位」或「静止 stall」判成功 →
  判成功后立刻 cancel JTC goal（避免它等 `goal_time: 5.0` 报 abort）
- 参数：`joint=finger_left`、`reach_tol=0.002`、`stall_vel=0.002`、`stall_time=0.3`、`grace_time=0.5`

### 10.2 用假 JTC 验的三条路径（无需真机）

用一个模拟器（`/joint_states` + `/gripper_controller/follow_joint_trajectory` 假 server）跑：

```
闭合（无阻挡）  target=0.0   → success=true  final_pos=0.0008  "到位"
张开            target=0.05  → success=true  final_pos=0.0492  "到位"
闭合（阻挡 0.015，模拟 3cm 方块）→ success=true  final_pos=0.0150  "夹到物体后停住"
```

第三条是关键：**夹到东西停住 → 判成功**，而不是等 JTC 报 abort。

### 10.3 方块坐标修正

`CUBE_Z: 0.118 → 0.015`（桌面与 base_link 同平面，3cm 立方体中心 = 0.015）。
改完重新规划：16 个 stage 仍然 `Task planning succeeded, 1 solution(s)`。
这样 `place`(TCP z=0.056) 不再把方块压到桌面以下（方块底面落在 0.041，距桌面 4cm）。

---

## 11. M4 收尾记录（2026-11-21）

一条 task + 自定义 `GripperGrasp` stage + 自研 `executeChain()` 已完成并验证：

| 验证项 | 结果 |
|---|---|
| 16 个 stage 规划（含 2 个 GripperGrasp） | ✅ `Task planning succeeded, 1 solution(s)` |
| `execute:=false` 默认只规划 | ✅ 打印"只规划，不驱动真机" |
| `execute:=true` 展开解 | ✅ "执行计划展开为 16 段" |
| stage 顺序与分发 | ✅ current 跳过 → home 37 点送 `/execute_trajectory` |
| 夹爪 action 三种路径（假 JTC） | ✅ 到位 / 到位 / 夹到停住 |
| 真机执行 | ⏳ 待 M5：需要真机 + 控制器 active |

启动方式：

```bash
ros2 launch dm_armx_bringup dm_armx.launch.xml                 # 终端 1：真机 + move_group + rviz
ros2 launch dm_armx_bringup pick_place_demo.launch.py          # 终端 2：只规划（默认）
ros2 launch dm_armx_bringup pick_place_demo.launch.py execute:=true   # 真的执行（危险）
```

第二个 launch 现在会同时起 `gripper_grasp_server`（action server），`execute:=true` 时执行器才调得到它。

---

## 12. 真机跑通记录（2026-11-21 23:38，17 段全过）

```
执行 [home] → [ready] → [open gripper (prepare)] → [pre-grasp] → [descend]
→ [close gripper] → [attach cube] → [lift] → [pre-place] → [place]
→ [open gripper] → [detach cube] → [retreat] → [ready (return)] → [home (return)]
整条任务执行完成
```

收尾姿态：`joint1..6 = -1.085, -0.018, -0.005, -0.002, -0.037, -0.054`（= home），夹爪 0.049（开）。

### 12.1 为了让它在真机上跑通，改了这些（全是实测踩出来的）

| # | 现象 | 根因 | 修法 |
|---|---|---|---|
| 1 | `open gripper` 6 s 超时，指停在 0.0148 | 10 N 限力拉不动：闭合端静摩擦 ≈15 N（PROJECT_STATUS 里记过） | server 运动时用 `move_force_n=45 N`，到位/夹稳后降回目标 10 N |
| 2 | 夹到方块却报超时 | 瞬时速度判静止被采样噪声打断 | 改 0.5 s 窗口判位移（`<2 mm` 算停住） |
| 3 | JTC 5 s 后 abort，"goal_time_tolerance exceeding" | 轨迹 `time_from_start` 固定 1 s，真机跟不上 | 按距离给 `|Δ|/0.02`，夹在 2~8 s |
| 4 | 第二段起 `start point deviates ... 0.01 at joint5` | 段间没等真机到位、move_group 状态没跟上 | 每段成功后按 `/joint_states` 等到 2 mm 内再发下一段；`allowed_start_tolerance` 0.01→0.1 |
| 5 | 一段都动不了，`deviates at joint2` | **3 个残留的假 `/joint_states` 发布器**（headless 测试用的 pub_ready.py）把 move_group 的当前状态冻在 ready | 杀掉；并且 `CurrentState` 是走 `get_planning_scene` 服务拿状态的，所以**任何假发布器都会污染规划起点** |
| 6 | `CheckStartStateCollision failed: cube - end_link` | 掌部贴着方块时起点就被判碰撞 | `allow cube collisions` 从 `ready` 之后挪到 `current` 之后（最前） |

另外新增一段 `open gripper (prepare)`（在 `pre-grasp` 之前），保证接近时夹爪是张开的。

### 12.2 唯一没成的：这次没夹到方块

`close gripper` 报"到位 (final_pos=0.0020)"——闭合到 2 mm 说明**指间没有东西**（真空夹）。
原因是前几次失败时掌部已经把方块推离原位。把方块放回 `(-0.044, -0.318, 0.015)` 再跑一次即可验证真实抓取。

### 12.3 真实抓取验证成功（2026-11-21 23:52）

```
[gripper_grasp_server]: 成功: 夹到物体后停住 (final_pos=0.0148)   ← 两指间距 29.6 mm ≈ 3cm 方块
...
[gripper_grasp_server]: 成功: 到位 (final_pos=0.0482)            ← 放置后张开
[mtc_tutorial]: 整条任务执行完成
```

**完整 pick & place 已在真机上跑通**：17 段全部执行，夹爪在 `descend` 末端夹住 3cm 方块（0.0148 → 间隙 29.6 mm），
抬起、运送、`place` 下降、张开释放，最后回 home。

收尾姿态 = home（`-1.086, -0.018, -0.005, -0.002, -0.037, -0.054`），夹爪 0.0486（开）。

剩下的（第二版）：视觉检测替换写死坐标、桌面碰撞体、多方案/失败重试。

---

## 13. 参数化 + home 闭爪（2026-11-22）

### 13.1 全部可调参数挪进 `src/dm_armx_config/config/mtc_params.yaml`

改完只重启节点即可，不用重编。`pick_place_demo.launch.py` 同时喂给 `mtc_tutorial` 和 `gripper_grasp_server`。

| 参数 | 缺省 | 说明 |
|---|---|---|
| `cube_xyz` | `[-0.044,-0.318,0.015]` | 方块中心（base_link） |
| `cube_size` | 0.03 | 边长 |
| `approach_height` | 0.05 | ⚠️ 顶抓可达上限 z≈0.17，别超 0.06 |
| `lift_height` | 0.04 | ⚠️ 同上 |
| `place_height` | 0.05 | 放置点上方多高下降 |
| `tcp_offset` | 0.16539 | link6 → 两指中心 |
| `grasp_yaw` | 1.5708 | 开口朝向（工具朝下是 Ry180 + 该 yaw） |
| `gripper_open/close` | 0.05 / 0.0 | finger_left 位置 |
| `grasp_force` | 10.0 | 夹紧力（运动时由 server 的 `move_force_n=45` 顶） |
| `vel_scale/acc_scale` | 0.1 | × joint_limits 的 0.5 rad/s |
| `stage_timeout/gripper_timeout` | 10 / 6 | 超时（s） |
| `max_solutions` | 5 | 解的数量 |
| `execute/dry_run` | false/false | 执行开关 / 只打印分段 |

启动时节点会打印生效值：
```
参数: cube=(-0.044,-0.318,0.015) size=0.030 approach=0.050 lift=0.040 place=0.050 tcp=0.16539 yaw=1.571 force=10.0 vel=0.10 open=0.050 close=0.000
```

### 13.2 home 处夹爪闭合

task 末尾新增第 18 段 `close gripper (home)`：`home (return)` 之后把夹爪合上，
所以每次跑完停在 home + 闭合。下次开局走 `home → ready → open gripper (prepare)` 再张开。

验证：`task stages: 18`，规划成功（无真机、只有 move_group 的环境下也通过）。

---

## 14. `execute:=true` 不生效 + 串口默认值（2026-11-22）

### 14.1 `execute:=true` 但节点打 `execute=false`

根因：`mtc_params.yaml` 里也写了 `execute: false`，参数文件排在 launch 的 dict 之后覆盖了它。
**运行时开关不能放 yaml**。

修法：
- `mtc_params.yaml` 删掉 `execute` / `dry_run`
- launch 用 `DeclareLaunchArgument` 传：`execute`（默认 false）+ 新增 `dry_run`（默认 false）

验证（不需要真机，只要 move_group）：

```bash
ros2 launch dm_armx_bringup pick_place_demo.launch.py execute:=true dry_run:=true
# 期望：execute=true / 执行计划展开为 18 段 / 只打印不动作
```

### 14.2 串口默认值改成 udev 稳定名

`/dev/ttyACM0` 会因为插拔顺序变成 ACM1，而 `99-dm-can.rules` 早就建了 `/dev/dm_can`。
默认值统一改成 `/dev/dm_can`：

- `src/dm_armx_config/config/DM_Armx.urdf.xacro`
- `src/dm_armx_bringup/launch/dm_armx.launch.xml`、`test_mit.launch.xml`、`test_motors.launch.xml`

换别的适配器时用 `serial_port:=/dev/ttyACM?` 覆盖。

---

## 15. 两个 bringup 同时跑 → 控制器起不来（2026-11-22）

现象：`execute:=true` 一执行就在第一段 ABORTED，机械臂不动。

日志链：

```
spawner_arm_controller: Controller already loaded, skipping load_controller
spawner_arm_controller: Failed to activate controller : arm_controller
controller_manager: Aborting, no controller is switched! ('STRICT' switch)
current_state_monitor: Didn't receive robot state ... latest received state has time 0.000000
trajectory_execution_manager: Failed to validate trajectory: couldn't receive full current joint state within 1s
```

根因：同一时刻有**两个 `controller_manager`**（一个旧 bringup 没退 + 新起的）。
spawner 从旧的 CM 查到"已加载"，却向新的 CM 发 switch → 新 CM 里根本没有这个控制器 → STRICT 交换全废 →
`joint_state_broadcaster` 没起来 → move_group 收不到 `/joint_states`（时间戳 0）→ 一切执行都 ABORT。

**开跑前必查**：

```bash
ros2 node list | grep -c '^/controller_manager$'   # 必须是 1
ros2 control list_controllers                       # 必须 4 个 active
```

多于 1 就把旧的 bringup `Ctrl-C` 掉再起。

---

## 16. 执行器竞态：轨迹其实成功了却报失败（2026-11-22）

现象：`执行 [home]（9 个轨迹点）` → **9 ms 后**报 `stage [home] 执行失败`，
但 move_group 那边是成功的：

```
moveit.simple_controller_manager: Goal request accepted!
moveit.simple_controller_manager: Controller 'arm_controller' successfully finished
trajectory_execution_manager: Completed trajectory execution with status SUCCEEDED
```

原因：`runSubTrajectory()` 里用 `std::promise` 等结果，但同时出现
`rclcpp_action: unknown goal response / unknown result response` —— 一个不属于本次
goal 的响应把 promise 提前置成了 false。（`promise->set_value` 第二次被调用会抛异常，
异常落进 executor 线程，行为更不可预测。）

修法（已在 `mtc_tutorial.cpp`）：

- 加 `goal_response_callback`：goal 被拒绝时明确打印并置 false
- `set_value` 全部包 `try/catch`（重复设置不会再把异常抛进 executor）
- `result_callback` 打印 `code` 和 `error_code`，并打印本段耗时

现在每次执行都会看到：

```
执行 [home]（1 个轨迹点） ...
  轨迹结果 code=4 error_code=1
  轨迹结果 ok=1 用了 0.09 s
```

（`code=4` = SUCCEEDED）

---

## 17. 起点已在 home 时第一段失败（2026-11-22）

现象：`执行 [home]（1 个轨迹点）` 立刻失败：

```
轨迹结果 code=6 error_code=-4            ← ABORTED / CONTROL_FAILED
move_group: Controller 'arm_controller' failed with error INVALID_GOAL:
            Current goal preempted by new incoming action.
```

原因：臂**已经在 home**，这一段规划出来是**1 个点（零位移）**的退化轨迹；
JTC 收到这种 goal 会直接报 INVALID_GOAL，MoveIt 判 ABORTED，执行器于是中止整条链。
上次跑完停在 home（现在还会收尾闭爪），所以**再跑一次必然命中**。

修法：执行器跳过退化轨迹（`getWayPointCount() <= 1` 或 `getDuration() < 0.05`）：

```
执行 [home]（无位移，跳过）
```

验证：从 home 起跑，`home` 被跳过 → `ready`(3.6 s) → `open gripper (prepare)` →
`pre-grasp`(19 s) → `descend` → `close gripper`（**夹到物体后停住 0.0148**）→ … →
`home (return)` → `close gripper (home)`（0.0019）→ `整条任务执行完成`。
