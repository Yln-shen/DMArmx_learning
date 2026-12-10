# 视觉抓取接入 Plan（detector → MTC pick&place）

> **状态**：Phase 2 计划，待确认。**本文件不含实现代码改动**。
> 上游输入：`ARMWORK.md`（五阶段流程）、`MTC抓取_runbook.md`（臂侧已真机跑通）、`手眼标定_runbook.md`。
> 决策来源：2026-11-26 Phase 1 访谈（14 条决策，见 §0）。

---

## 0. 需求一句话

把 `/detector/cube_info` 的单目 2D 检测，用固定平面 + 手眼矩阵换成 `base_link` 下的抓取位姿，
驱动已在真机跑通的 MTC 任务**跑一次**：检测 → 抓 → 放到 SRDF `place` → 回 home。

### 0.1 访谈确定的决策

| # | 项 | 结论 |
|---|---|---|
| 1 | 深度 | 固定平面，方块中心 `z = cube_size/2`，**不做 PnP** |
| 2 | 桌面 | 视为 `base_link` 的 `z = 0` |
| 3 | 尺寸 | 先写死 `0.03`（单一来源：`visual_grasp.yaml`） |
| 4 | 多目标 | 选**面积最大**（`width*length`） |
| 5 | yaw | 按检测角度对齐，`mod 90°` |
| 6 | 稳定判定 | **orchestrator** 内做（连续 N 帧 < 5 mm） |
| 7 | 视觉桥 | 新建 **Python** 包，`vision_bridge` |
| 8 | 编排 | 同包 `pick_place_orchestrator`，Python |
| 9 | MTC 触发 | 新增 `/pick_place/run` **服务**，MTC 常驻可重入 |
| 10 | 手眼 | `dm_armx_handeye_fixed_corrected.calib` 的矩阵抄成参数 |
| 11 | 流程 | 一次：检测 → 抓 → 放 `place` → 回 home |
| 12 | 放置高度 | 不改（keep `place` TCP z=0.056，高位松手），先观察 |
| 13 | 失败 | 报错即停，不自动重试 |
| 14 | 消息 | `CubeInfo` 改成 `cx, cy, width, length, angle` |

### 0.2 权威手眼矩阵（`~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib`）

```
T_base_camera_optical:
  translation: (0.14915930999143573, -0.4325509616685196, 0.6747890949987367)
  quaternion xyzw: (0.9951319669951081, -0.009391715041287121, -0.09333913617231916, -0.030198834607242542)
```

与 `log/handeye/pick_probe.json` 的 `C_new` 完全一致（探针修正已回写）。
相机光轴与竖直方向夹角 ≈ **11.2°**（R 第三列 `(-0.1852, 0.0619, -0.9808)`），是斜俯视，不能当正下视处理。

---

## 1. 现状事实（改动的前提，均已核对）

| # | 事实 | 位置 |
|---|---|---|
| F1 | detector 只发 2D 像素，`camera_info` 收了但标注"暂未使用" | `src/detector/src/cube_detector_node.cpp:126` |
| F2 | `CubeInfo.msg` 是 `x,y,z,roll,pitch,yaw`，节点却在填 `cx/cy/width/length/angle` | `src/dm_armx_interfaces/msg/CubeInfo.msg` |
| F3 | `CubesMsg`/`CubeInfo` **没进 rosidl**，只生成了 `PoseCommand.msg` 和 `GripperGrasp.action` | `src/dm_armx_interfaces/CMakeLists.txt:12` |
| F4 | MTC 的方块坐标来自参数 `cube_xyz`，启动读一次；`main()` 规划一次后 `join()`，不再重规划 | `mtc_tutorial.cpp:74`、`:661` |
| F5 | 规划场景里的方块是**另一处硬编码** `z=0.118`，与 yaml 的 `0.015` 已不一致 | `mtc_tutorial.cpp:276` |
| F6 | 抓取位姿 = `Rz(grasp_yaw) * Ry(π)`，由 `P.update()` 从参数算 | `mtc_tutorial.cpp:56-59` |
| F7 | `js_sub_` 在**节点默认回调组**（MutuallyExclusive）；`executeChain` 靠它判到位 | `mtc_tutorial.cpp:246`、`waitForState()` |
| F8 | `detector` 发布用 `SensorDataQoS` | `cube_detector_node.cpp:31,44` |
| F9 | URDF 里没有 `camera_link`，手眼只存在于 yaml | `grep -rn camera src/dm_armx_description/urdf` 无结果 |
| F10 | install 是复制安装，改 Python 也要 `colcon build` | `PROJECT_STATUS.md` §1 |

---

## 2. 数据流与执行上下文

```
[相机进程]   /image_raw (SensorDataQoS, frame=camera_optical_frame, 640×480 bgr8)
                │
[detector]   帧回调 → 工作线程 → 检测 → /detector/cube_info (CubesMsg, SensorDataQoS, ~100 Hz)
                │
[vision_bridge 新]  订阅 cube_info + camera_info（SensorDataQoS）
                │  像素 → 去畸变 → 射线 → 与 z=size/2 平面求交 → base xy
                │  取面积最大的一个 → /vision/target (PoseStamped, base_link, ~100 Hz)
                ▼
[pick_place_orchestrator 新]  订阅 /vision/target
                │  连续 N=5 帧、位置散布 < 5 mm、yaw 散布 < 5° → 取均值
                │  调 /pick_place/run (srv)，等结果
                ▼
[mtc_tutorial 改]  服务回调（独立回调组）→ 忙标志 → 更新规划场景方块 → 建 task → plan → executeChain
                │  /execute_trajectory + /gripper_grasp (action)
                ▼
[move_group + gripper_grasp_server]
```

各环节执行上下文：

| 环节 | 上下文 | 阻塞时长 | 说明 |
|---|---|---|---|
| detector | 独立 `std::thread` | 每帧 ~ms | 不改 |
| vision_bridge | 单线程 executor 回调 | ~µs | 纯算术，无服务调用 |
| orchestrator | 单线程 executor + 定时器 | 调用服务时阻塞 **≤ 120 s** | 单独回调组或干脆用同步 client |
| mtc_tutorial service | **独立 MutuallyExclusive 回调组** | 规划 + 执行 **30~120 s** | 必须与 `js_sub_` 分离，见 §5 风险 R1 |

---

## 3. 接口设计

### 3.1 `dm_armx_interfaces/msg/CubeInfo.msg`（改）

```
# 单个方块的 2D 检测结果（像素 / 度），3D 由 vision_bridge 换算
float32 cx        # 中心 x（像素）
float32 cy        # 中心 y（像素）
float32 width     # 外接矩形短边（像素）
float32 length    # 外接矩形长边（像素）
float32 angle     # 外接矩形角度（度，约定见 §4.3）
```

### 3.2 `dm_armx_interfaces/srv/PickPlace.srv`（新）

```
geometry_msgs/PoseStamped target   # base_link 下方块中心；orientation 只承载绕 Z 的 yaw
float32 cube_size                  # 方块边长（m），用于规划场景
---
bool success
string message                     # 失败原因：忙 / 无目标 / 规划失败 / 执行第 N 段失败
```

### 3.3 `/vision/target`（新话题）

`geometry_msgs/PoseStamped`，`frame_id = base_link`：
- `position` = 方块中心（z 已由平面假设定好）
- `orientation` = **仅绕 Z 的 yaw**（`z=sin(yaw/2), w=cos(yaw/2)`）
- 语义：只回答"方块在哪、朝哪"，**不回答"夹爪怎么摆"**。工具朝下的 `Rz(yaw)·Ry(π)` 仍由 MTC 组
- 无有效目标时**不发布**（orchestrator 靠超时兜底），不发 NaN

### 3.4 `/pick_place/run`

- 服务端：`mtc_tutorial`（常驻，不再启动即规划）
- 忙时立即返回 `success=false, message="busy"`
- `execute:=false` 时只规划并返回 `success=true, message="planned only (execute=false)"`
- 超时：orchestrator 侧 120 s

### 3.5 `vision_bridge` 参数（`src/dm_armx_visual_grasp/config/visual_grasp.yaml`）

| 参数 | 缺省 | 来源/说明 |
|---|---|---|
| `cube_size` | 0.03 | 唯一尺寸来源；`z = cube_size/2` |
| `he_translation` | `[0.149159, -0.432551, 0.674789]` | `fixed_corrected.calib` |
| `he_quaternion` | `[0.995132, -0.009395, -0.093339, -0.030199]` | 同上（xyzw） |
| `image_topic` / `camera_info_topic` | `/image_raw` / `/camera_info` | 与 `usb_camera` 一致 |
| `cube_topic` | `/detector/cube_info` | |
| `target_topic` | `/vision/target` | |
| `ray_len_min` / `ray_len_max` | 0.30 / 1.20 | 交点距相机过近/过远即丢弃 |
| `max_xy_radius` | 0.75 | 交点距 base_link 原点过远即丢弃（工作空间护栏） |

### 3.6 `pick_place_orchestrator` 参数

| 参数 | 缺省 | 说明 |
|---|---|---|
| `stable_frames` | 5 | 连续有效帧数 |
| `stable_pos_tol` | 0.005 | 位置散布上限（m） |
| `stable_yaw_tol` | 0.087 | yaw 散布上限（rad，5°） |
| `wait_timeout` | 10.0 | 等目标的总超时（s），超时退出码 1 |
| `service_wait` | 120.0 | 等 `/pick_place/run` 结果（s） |
| `cube_size` | 0.03 | 透传给服务 |

---

## 4. 算法

### 4.1 像素 → base 平面点

```
1) 去畸变：cv2.undistortPoints([u,v], K, D) → (u', v')（用 CameraInfo 的 K/D，不用 ost.yaml）
2) 相机系射线：d_cam = normalize(K⁻¹ [u', v', 1])
3) 转到 base：  o = t_he,  d = R_he · d_cam
4) 与平面求交： z_plane = cube_size/2
               s = (z_plane − o.z) / d.z          # d.z 必须 < 0（俯视）
               P = o + s · d
5) 护栏：      s ∈ [ray_len_min, ray_len_max]  且  ‖P.xy‖ ≤ max_xy_radius，否则丢弃
```

### 4.2 yaw

不做 PnP，用"沿检测到的边方向再取一个像素点，两点都投到平面，求连线方向"：

```
P1 = project(cx, cy)
P2 = project(cx + L·cosθ, cy + L·sinθ)      # θ = angle→rad，L = 10 px
yaw = atan2(P2.y − P1.y, P2.x − P1.x)       # base 系，绕 +Z
```

这样相机 11.2° 的倾斜和 roll 自动被吸收，不需要单独推旋转公式。

### 4.3 两个必须实测确认的符号/约定

| 项 | 为什么要验 | 怎么验 |
|---|---|---|
| `minAreaRect` 的 `angle` 范围与符号 | OpenCV 4/5 返回 `[-90,0)` 或 `[0,90)`，`angle` 是"边方向"还是"法向"因版本而异；符号错会让夹爪反向歪 2θ | 把方块手动转 +30°，记录 angle 变化方向 |
| 图像 y 轴向下 | θ 在图像坐标里定义，不校正会让 yaw 镜像 | 同上，一次实验同时确认 |

### 4.4 yaw 等价类

方块 90° 对称，`yaw` 与 `yaw ± k·90°` 等价。折到 `[−45°, 45°)`：

```
yaw = ((yaw + π/4) mod (π/2)) − π/4
```

⚠️ 已知限制：这个折法不参考腕部当前朝向，理论上可能选出"要拧 90° 手腕"的解。
第一版接受（规划失败会明确报错）；若真机频繁失败，改成"在 4 个等价解里选与当前 link6 yaw 差最小的"（需要从 `/joint_states` 做一次 FK）。

### 4.5 选目标

在通过护栏的候选里取 `width*length` 最大者。面积为 0 或字段非法（NaN）→ 丢弃。

---

## 5. 改动范围（文件清单）

### 5.1 新建

| 文件 | 内容 | 量 |
|---|---|---|
| `src/dm_armx_interfaces/srv/PickPlace.srv` | §3.2 | 7 行 |
| `src/dm_armx_visual_grasp/package.xml` | `ament_python`，依赖 rclpy / sensor_msgs / geometry_msgs / dm_armx_interfaces | ~20 行 |
| `src/dm_armx_visual_grasp/setup.py` + `setup.cfg` | 两个 entry point：`vision_bridge` / `pick_place_orchestrator` | ~30 行 |
| `src/dm_armx_visual_grasp/resource/dm_armx_visual_grasp` | 空标记文件 | — |
| `src/dm_armx_visual_grasp/dm_armx_visual_grasp/vision_bridge.py` | §4 全部算法 | ~150 行 |
| `src/dm_armx_visual_grasp/dm_armx_visual_grasp/pick_place_orchestrator.py` | 稳定判定 + 服务调用 | ~110 行 |
| `src/dm_armx_visual_grasp/config/visual_grasp.yaml` | §3.5 + §3.6 | ~25 行 |

> 包名 `dm_armx_visual_grasp` 是提议，可改（改的话只影响这一处清单）。

### 5.2 修改

| 文件 | 改什么 |
|---|---|
| `src/dm_armx_interfaces/msg/CubeInfo.msg` | 字段换成 §3.1 |
| `src/dm_armx_interfaces/CMakeLists.txt` | `rosidl_generate_interfaces` 加 `msg/CubeInfo.msg`、`msg/CubesMsg.msg`、`srv/PickPlace.srv` |
| `src/dm_armx_interfaces/package.xml` | 加 `<depend>geometry_msgs</depend>` |
| `src/dm_armx_commander/src/mtc_tutorial.cpp` | 见 §5.3 |
| `src/dm_armx_bringup/launch/pick_place_demo.launch.py` | 去掉"启动即规划"的语义（MTC 改为常驻等服务）；`execute`/`dry_run` 参数保留 |
| `src/dm_armx_config/config/mtc_params.yaml` | 删 `cube_xyz`、`grasp_yaw`（改由服务传入）；其余保留 |

### 5.3 `mtc_tutorial.cpp` 的具体改动

| 位置 | 改动 | 理由 |
|---|---|---|
| `MtcParams` | 保留 `cube_x/y/z`、`grasp_yaw` 作为**运行期字段**，不再是配置项 | 服务每次覆盖 |
| `setupPlanningScene()` | 签名改 `setupPlanningScene(const PoseStamped& target, float size)`，删掉硬编码 0.118 | F5，幽灵方块 |
| `doTask()` | 返回 `bool`；失败路径返回 false 不抛 | 服务要回传成败 |
| `createTask()` | 不改结构，继续读 `P.cube_*` / `P.grasp_quat` | 最小改动 |
| 新增 `handlePickPlace(req, res)` | 忙标志 `std::atomic_flag` / `try_lock` → 写 `P` → `P.update()` → setupPlanningScene → doTask → 填 response | §3.4 |
| `main()` | 去掉启动即 `doTask()`；新建 service + **独立 callback group**；`js_sub_` 移到另一个 group；`rclcpp::spin` | F7 / R1 |

---

## 6. 安全保护（真机）

1. **`execute` 默认 false**：默认只规划。真机第一次跑必须显式 `execute:=true`。
2. **速度缩放**：每个 stage 显式 `setVelocityScalingFactor(0.1)`（现有行为，不改）。
3. **工作空间护栏**：bridge 侧 `ray_len` + `max_xy_radius` 双重过滤；超界目标不发布 → orchestrator 超时退出，机械臂不动。
4. **忙标志**：服务重入直接拒绝，不会出现两条 task 抢同一个 move_group。
5. **失败不重试**：任何一段失败立即中止，回传段名。
6. **不新增**：不建桌面碰撞体（沿用 `MTC抓取_runbook.md` §0 决策 2）—— 意味着顶抓下降仍可能穿桌，这一点第一版接受，但**方块 z 必须靠 V1 校验**，否则会变成"下降到桌子里"。
7. **失能/看门狗**：本次不改驱动层。注意 `PROJECT_STATUS.md` §7 第 17 条：强杀 `ros2_control_node` 不会失能。

---

## 7. 异常路径

| 场景 | 表现 | 处理 |
|---|---|---|
| `camera_info` 未到达 | bridge 无法去畸变 | 不发布目标；1 Hz 日志；orchestrator 超时退出码 1 |
| 检测为空（无方块） | 无 `cubes` | bridge 不发布；同上 |
| 射线朝上 / 不与平面相交（`d.z ≥ 0`） | 几何异常 | 丢弃该候选 |
| 交点距离越界 / 半径越界 | 目标不可达 | 丢弃并 1 Hz 警告 |
| 多个方块 | — | 取面积最大 |
| yaw 抖动 > 5° | 稳定判定不过 | 继续等，直到 `wait_timeout` |
| 服务忙 | 上一条还在跑 | 立即返回 `busy`，orchestrator 打印并退出码 1 |
| `task_.plan()` 失败 | IK 无解 / 起点碰撞 | `success=false`，message 带 `"planning failed"` |
| 执行某段失败 | `executeChain` 返回 false | `success=false`，message 带段名 |
| `execute:=false` | 只规划 | `success=true`，message 明确写 `planned only`，orchestrator 打 WARN |

---

## 8. 验证方法

### M0 物理校验（写代码之前，一次性）

**V1｜投影校验（解决 z 矛盾）**

方块放回真机抓成功过的位置 `(-0.044, -0.318)`，把 `(-0.044, -0.318, 0.015)` 用修正矩阵的逆 + `K` **反投影到图像**，与检测框中心对比：

- 通过：偏差 < 10 px（≈ 1.3 cm）
- 不通过：先查 `fixed_corrected` 矩阵或平面假设，**不要往下写代码**

判读：历史上 PnP 探针指向桌面 `z≈0.118`，而 MTC 在 `0.015` 抓成功过。若投影差 ~70 px，说明这两个事实之一有 10 cm 量级的问题。

**V2｜检测稳定性 + angle 约定**

连续录 10 s `/detector/cube_info`：

- 位置抖动（`cx/cy` 标准差）应 < 3 px
- 同时做一次"方块手动转 +30°"，记录 `angle` 变化方向，定下 §4.3 的符号

> 这两个验证用 `/tmp` 下的一次性脚本，**不进仓库**（ARMWORK：不生成测试文件）。

### M1 消息统一
`colcon build --packages-select dm_armx_interfaces detector` 通过；`ros2 topic echo /detector/cube_info --once` 有数据。

### M2 bridge 输出
静止方块：`ros2 topic echo /vision/target`，xy 抖动 < 3 mm；把方块平移 5 cm，目标 xy 跟着变 5 cm（方向正确）。

### M3 只规划闭环
`execute:=false` 起 MTC + orchestrator：服务返回 `planned only`，日志 `task stages: 18` + `Task planning succeeded`。

### M4 真机一次
`execute:=true`，速度缩放 0.1，方块放在 V1 验证过的位置：抓起来 → 放到 `place` → 回 home。

### M5 换位复测
方块放 3 个不同位置（包含 yaw 分别 ≈0°/15°/30°各一次），3 次都成功。

---

## 9. 不做什么（范围围栏）

- 不改 detector 的算法与参数（只改 `CubeInfo.msg` 字段定义）
- 不做 PnP、不做闭环视觉伺服（抓取过程中不再看相机）
- 不改 `place` 姿态、不建桌面碰撞体
- 不做多目标连续抓取、不做重试、不做取消（服务不可取消）
- 不改手眼标定流程、不发 `camera_link` 的 TF
- 不改驱动层、不碰 ros2_control / 夹爪力控
- 不新增测试文件到仓库

---

## 10. 风险

| # | 风险 | 影响 | 对策 |
|---|---|---|---|
| R1 | service 回调阻塞 `js_sub_` | `waitForState` 全超时 → 每段都"失败" | 独立 callback group（§5.3 最后一行），并在 M3 阶段用 `execute:=false` 先验证回调不被饿死 |
| R2 | 平面假设错 10 cm | 目标整体偏 2~3 cm，抓空或撞桌 | M0 的 V1 必须先过 |
| R3 | 3 cm 方块只有 ~22×22 px | 检测丢帧/中心抖动 | M0 的 V2 量化；必要时只改 `detector_params`（参数，不算改算法） |
| R4 | yaw 符号错 | 夹爪歪 2θ，夹到棱边 | M0 的 V2 定符号；夹爪行程 50 mm > 对角线 42.4 mm，歪了也能夹但会滑 |
| R5 | yaw 折 90° 挑了要拧大角度的解 | 规划失败 | 报错即停；严重时再改成"选最近等价解" |
| R6 | 规划场景方块与目标不同源 | 碰撞检查失真 | `setupPlanningScene(target)` 单源（§5.3） |
| R7 | 复制安装 | 改了 Python 不 rebuild 却以为生效 | 每次改完 `colcon build --packages-select dm_armx_visual_grasp` |

---

## 11. 里程碑

| 里程碑 | 内容 | 通过标准 |
|---|---|---|
| **M0** | V1 投影校验 + V2 稳定性/符号 | 偏差 < 10 px；抖动 < 3 px；符号确定 |
| **M1** | 消息统一 + rosidl | 两个包编译过，话题有数据 |
| **M2** | `vision_bridge` | `/vision/target` 的 xy 抖动 < 3 mm，方向正确 |
| **M3** | orchestrator + MTC 服务（`execute:=false`） | 规划成功，且 service 期间 `/joint_states` 不断流 |
| **M4** | 真机一次 | 抓起 → 放到 place → 回 home，全段成功 |
| **M5** | 3 个位置/3 个 yaw | 3/3 成功 |

---

## 12. 实施进展（2026-11-26）

### 12.1 已完成并验证

| 里程碑 | 验证方式 | 结果 |
|---|---|---|
| M1 消息统一 | `colcon build --packages-select dm_armx_interfaces detector` | 通过；`/detector/cube_info` 有数据 |
| M2 vision_bridge | 合成图像 + 合成内参，喂已知像素 | `(267.36,169.05)` → `(-0.04422,-0.31764)`，**xy 误差 0.4 mm** |
| M3 MTC 服务 + orchestrator | 无真机（move_group + 假 `/joint_states`） | 18 段规划成功；`busy`/`invalid z`/`planning failed` 三条失败路径均正确；稳定判定 + 服务调用 + 退出码 0 |

真机相关的 V1/V2/M4/M5 **未做**（需要方块实体在视野内）。

### 12.2 过程中发现并修复的 5 个阻塞问题

这些都不在原计划里，但不修就无法运行：

| # | 问题 | 现象 | 修法 |
|---|---|---|---|
| 1 | OpenCV 5 拆出 `geometry` 模块 | `contourArea/minAreaRect` 未声明，detector 编译失败 | `detector.hpp` 加 `<opencv2/geometry.hpp>`；CMake 加 `geometry` 组件 |
| 2 | Lyrical 的 cv_bridge 头文件改名 | `cv_bridge/cv_bridge.h` 不存在 | 改 `<cv_bridge/cv_bridge.hpp>` |
| 3 | detector 没有构建目标、也没有 `main()` | 编译产物根本不存在 | CMake 加 executable + 依赖；补 7 行 `main()` |
| 4 | **`approxPolyDP` 容差 0.02 太小** | 3 cm 方块仅 ~21 px，`5×5` 闭运算磨圆角 ⇒ 逼近出 5~8 点，被 `!= 4` 拒掉；72 个（尺寸×角度）组合里 28 个失败 | `eps` 改 `0.05*peri`，同样 72 组 **0 失败** |
| 5 | 相机用 RELIABLE 发 921 KB 图像 | best-effort 订阅端只拿到 0.2 Hz | 改 `SensorDataQoS()` → 2.8 Hz；换 **CycloneDDS** 后 27.7 Hz |

### 12.3 两处几何修正（相对原计划 §4）

1. **与顶面求交，而不是中心高度**：检测到的是方块顶面（z=size）。按 z=size/2 求交会因相机 11° 倾斜产生 **5.2 mm** 系统横向偏差；按顶面求交后 **0.1 mm**。顶面中心与立方体中心同 x/y，所以只把输出 z 取 size/2。
2. **yaw 用 90° 周期的圆周平均**：方块 90° 对称，`-45.5°` 与 `+44.5°` 等价。线性平均会算出 0°（错 45°）。改成 4θ 圆周平均，散布判定也用等价类内偏差。

### 12.4 已知限制

| 限制 | 数值 | 影响 / 下一步 |
|---|---|---|
| Fast DDS 下 640×480 的 detector 只有 ~2 Hz | v.s. CycloneDDS 27.7 Hz | 静态抓取够用（5 帧稳定 ≈ 2.5 s）；要闭环就得换 RMW |
| 方块在图中仅 ~21 px | `min_area=200` ⇒ 面积下限约 14 px 见方 | 再远/再小就丢；分辨率不能降到 320×240（会变 ~11 px） |
| yaw 折到 ±45°，不参考腕部当前朝向 | 最坏要拧 90° | 规划失败会明确报错；需要时再改成"选等价解中最近的一个" |
| `place` 高位松手 | TCP z=0.056，离桌 4 cm | 用户已决定先观察 |

### 12.5 复现命令

```bash
cd /home/ylnn/DMArmx_learning && pixi shell

# 1. 相机（640×480，内参必须给，否则 K 全 0）
ros2 run usb_camera usb_camera_node --ros-args \
  -p camera_index:=4 -p camera_info_url:=file:///home/ylnn/DMArmx_learning/ost.yaml

# 2. detector（约 2 Hz；想拿到 ~28 Hz 就加 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp）
ros2 run detector cube_detector_node --ros-args --params-file src/detector/config/detector_params.yaml

# 3. 臂 + move_group（真机）
ros2 launch dm_armx_bringup dm_armx.launch.xml

# 4. MTC 服务端（常驻，不再自动规划）
ros2 launch dm_armx_bringup pick_place_demo.launch.py execute:=false

# 5. 视觉桥（常驻）+ 编排（一次运行，成功退出码 0）
ros2 run dm_armx_visual_grasp vision_bridge --ros-args \
  --params-file src/dm_armx_visual_grasp/config/visual_grasp.yaml
ros2 run dm_armx_visual_grasp pick_place_orchestrator --ros-args \
  --params-file src/dm_armx_visual_grasp/config/visual_grasp.yaml

# 手动单步调试（不经 orchestrator）
ros2 service call /pick_place/run dm_armx_interfaces/srv/PickPlace \
  "{target: {header: {frame_id: base_link}, pose: {position: {x: -0.044, y: -0.318, z: 0.015}, orientation: {z: 0.7071, w: 0.7071}}}, cube_size: 0.03}"
```

### 12.6 M4 首次真机执行结果（2026-11-26 23:33）

链路本身跑通了：视觉给目标 → orchestrator → `/pick_place/run` → MTC **18 段全部执行**，
服务返回 `success=1 message=ok`，耗时 139 s。

但 **没抓到**：`close gripper` 报 `final_pos=0.0019`（两指几乎合到底 = 指间无物）。
前序还有 `pre-grasp` 耗时 43.8 s / 439 点、多段「执行后姿态没完全到位」的警告。

#### 判定：视觉目标点偏了约 7~10 cm，不是臂的问题

用「机器人自己的 TCP」当标尺（TF 是精确的，JTC 到位误差 <1 mm）：

| 把 TCP 送到 | 预测像素 | 画面里实际位置 | 差 |
|---|---|---|---|
| ready 姿态（-0.148,-0.110,0.044） | (191, 22) | ≈(260, 35) | ~75 px |
| (0.000,-0.300,0.050) | (295, 152) | 画面顶边 ≈(400, 50) | >150 px |
| (0.025,-0.416,0.050)（= 画面中心对应点） | (319, 222) | **画面里看不到** | — |
| 只转 joint1 0.49 rad | — | 两位置都在画面**顶边**，水平移动 ~240 px | — |

臂端到位是准的（`link6` 实测 (0.0246,-0.4157,0.0502) vs 目标 (0.025,-0.416,0.05)），
所以问题在**相机侧**：`dm_armx_handeye_fixed_corrected.calib` 描述的相机位姿与当前实际不符。

注意：像素尺寸校验（22.6 vs 实测 22.5 px）只约束**距离**，约束不了横向偏移，两者不矛盾。

#### 待确认（决定下一步）

1. 相机（USB Webcam）在 2026-11-12 标定之后**是否被挪动/重新夹装**过？
2. 机械臂是否**重新上电/重新清零/拆装**过（关节 offset 漂移会让 TF 与真实姿态不符）？
3. 当前这台 "Generic USB Webcam" 是否就是标定（内参 + 手眼）用的那台？

任一为「是」，就需要**重做手眼标定**（`手眼标定_runbook.md`），之后同一条命令即可复跑 M4。

---

## 13. 真机全链路跑通（2026-12-01）

`检测 → bridge → orchestrator → /pick_place/run → MTC 18 段 → 真机抓放 → 回 home`
全部完成，`success=1 message=ok`，耗时 111 s。

关键证据：`close gripper: 夹到物体后停住 (final_pos=0.0146)` ⇒ 两指间距 29.2 mm = 3 cm 方块。
抓完后原位置绿色像素 600+ → 47，方块确实被搬到了 `place`。

### 13.1 之前「抓不到的」真正原因（三层，逐个修掉）

| # | 问题 | 现象 | 修法 |
|---|---|---|---|
| 1 | **joint1 offset 差 90°** | 初始姿态就与 RViz 不符；用户俯视判断"整体需逆时针转 90°" | 滑块标定时把 joint1 拖到 −90°，而真机是 0°（两者都"与轴对齐"）⇒ `offset −= π/2` → `−1.092647` |
| 2 | **改 offset 后没同步 2π 展开窗口** | joint6 报 **−6.126**（URDF 限位 ±3.14），JTC 要转一整圈才"到位" ⇒ 反复 `PATH_TOLERANCE_VIOLATED(-4)`、`descend` 直接失败 | `unwrap_min/max` 全部按 `新 offset − 旧 offset` 平移；joint6 变 `[−0.3544, 5.8956]` |
| 3 | `Rviz` 里底座外形转 90° | 纯外观（用户确认"只有底座外形转了"） | `base_link` 的 3 个 visual + collision 加 `rpy="0 0 1.5708"` |

> 教训：**改 offset 必须同时改 unwrap 窗口**，否则单圈绝对编码器的分支选择会错 2π，
> 表现是"初始位置对、一运动就废"，且 JTC 报的是 `-4`（路径容差）而不是明显的越界错误。

### 13.2 新增：相机在 RViz 里可见

`vision_bridge` 启动时发布（与换算同源，避免"显示一套、算一套"）：
- 静态 TF `base_link → camera_optical_frame`；
- 橙色视锥 + "camera" 标签 Marker，1 Hz 重发（`/vision_bridge/camera_marker`）。
- `moveit.rviz` 增加 TF 与 CameraMarker 两个显示。

### 13.3 遗留

- 多段报「执行后姿态没完全到位（继续）」：`waitForState` 的容差判据偏紧，不影响完成，可后续调。
- `place` 仍是高位松手（TCP z=0.056，离桌约 4 cm），用户此前决定先观察。

## 13. 生命周期化改造（2026-12-10）

启动顺序从"固定延时 + 编排器探针"改成"lifecycle_manager 按依赖顺序激活"。要点：

* 新包 `dm_armx_lifecycle`：`lifecycle_manager`（有序 configure/activate、preflight
  探针、1 Hz 健康轮询、逆序停止）+ `readiness.py`（探针库，支持从 ROS graph 反查类型）。
* lifecycle 节点：`detector`、`vision_bridge`、`gripper_grasp_server`、`mtc_tutorial`、
  `pick_place_orchestrator`；`usb_camera` 保持普通节点（手眼标定 runbook 依赖它
  `ros2 run` 即用），由 `topic:/camera_info` 探针门控。
* `mtc_tutorial` 采用"门面"方案：进程内 `mtc_node`（普通 Node，MTC 本体）+ `mtc_tutorial`
  （LifecycleNode，只做状态门面），因为 MTC 的 `loadRobotModel/PipelinePlanner`
  硬编码要求 `rclcpp::Node::SharedPtr`，而本发行版的 `LifecycleNode` 不是它的子类。
* 删除 `visual_pick_place.launch.py`；新增 `vision_nodes` / `vision_only` / `pick_place_nodes` /
  `grasp_once` 四个 launch，`pick_place_full` 改成单一管理器拓扑。
* 运维手册见 `lifecycle_运维_runbook.md`。
