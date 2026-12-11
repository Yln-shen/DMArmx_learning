# DMArmx · 6 轴机械臂真机系统集成

> **一句话**：把 7 台达妙（DM）伺服电机、`ros2_control`、MoveIt 2、MTC 抓取、单目视觉和生命周期编排，
> 集成成一条**上电即可复现**的「检测 → 抓取 → 放置」真机链路。

一台自己搭的桌面级 6 轴臂（3D 打印结构 + 达妙电机 + 平行夹爪），从电机 CAN 帧一直做到任务编排。
重点不是"能跑一次"，而是**每个失败模式都有判据、有归因、有回滚**。

<!-- TODO(发布前)：放一张 3 秒 GIF（上电 → 拖动示教 → 视觉抓取）和 demo 视频链接 -->
<!-- ![demo](docs/assets/demo.gif) -->
<!-- 📺 Demo 视频：<链接> -->

| | |
|---|---|
| **平台** | Ubuntu 26.04 · ROS 2 Lyrical（LTS）· 环境用 pixi 锁定（`pixi.lock`） |
| **语言** | C++17（驱动/控制/视觉节点）· Python（编排/标定/测试脚本） |
| **规模** | 10 个 ROS 2 包 · C++ 约 4.9k 行 · Python 约 8.2k 行（含基于官方例程改造的任务层） |
| **硬件** | 6 轴臂（DM4340P×3 + DM4310×3）+ DM4310 平行夹爪 + U2CAN 适配器 + USB 摄像头 |

---

## 目录

- [做到了什么](#做到了什么)
- [系统架构](#系统架构)
- [五个关键设计决策](#五个关键设计决策)
- [硬件与通信](#硬件与通信)
- [快速开始](#快速开始)
- [实测指标](#实测指标)
- [目录结构](#目录结构)
- [已知限制](#已知限制)
- [工程文档](#工程文档)
- [Roadmap](#roadmap)
- [角色与致谢](#角色与致谢)

---

## 做到了什么

| 能力 | 状态 | 说明 |
|---|:---:|---|
| 7 台电机单轴点动 / 位置控制 | ✅ | `test_motors.launch.xml` + `forward_position_controller` |
| MoveIt 规划 + 轨迹执行（真机） | ✅ | 6 轴 + 夹爪 JTC，到位误差 < 1 mm |
| MIT 阻抗模式 + 零刚度拖动示教 | ✅ | 重力前馈 + 阻尼，`kp=0 / kd=2.5` |
| 重力模型参数辨识 | ✅ | 120 姿态最小二乘，RMS 2.795 → **0.572 N·m** |
| 手眼标定 + 补偿 | ✅ | easy_handeye2 + 探针补偿，单点误差 < 5 mm |
| 单目 2D 检测（方柱） | ✅ | HSV + 形态学 + 四边形逼近 |
| 像素 → `base_link` 抓取位姿 | ✅ | 手眼矩阵 + 与顶面求交 |
| MTC 抓放（18 段）真机执行 | ✅ | 端到端一次 111 s（待优化，见 Roadmap） |
| 视觉 → 抓取全链路自动跑 | ✅ | 一条 launch 命令，无固定延时 |
| 生命周期编排 / 故障回滚 | ✅ | 顺序激活、preflight 探针、1 Hz 健康轮询、逆序停止 |
| 单元测试 / CI / 仿真 | ⬜ | 进行中，见 Roadmap |
| 力控 / 阻抗控制（末端） | ⬜ | 见 Roadmap |

---

## 系统架构

```mermaid
flowchart TB
  subgraph TASK["任务层"]
    ORCH["pick_place_orchestrator<br/>目标稳定判定 / 派发 / 状态机"]
    MTC["mtc_tutorial<br/>MTC 18 段抓放"]
    LM["lifecycle_manager<br/>preflight · 顺序激活 · 健康轮询"]
  end

  subgraph PERCEPTION["视觉层"]
    CAM["usb_camera_node<br/>V4L2 · 640×480"]
    DET["detector<br/>HSV + 四边形"]
    VB["vision_bridge<br/>手眼 → base_link"]
  end

  subgraph PLAN["规划层"]
    MG["move_group · MoveIt 2"]
    CTRL["arm_controller / gripper_controller<br/>JointTrajectoryController"]
  end

  subgraph CONTROL["控制层"]
    CM["ros2_control_node<br/>100 Hz"]
    HW["dm_armx_hardware<br/>SystemInterface 插件"]
  end

  subgraph DRIVER["驱动层（C++）"]
    J["dm_joint<br/>换算 · 软限位 · 2π 展开 · 使能"]
    B["dm_bus<br/>收发 · 反馈缓存 · 寄存器"]
    F["dm_frames<br/>帧编解码（纯函数）"]
    S["dm_serial<br/>termios 非阻塞 · TIOCEXCL"]
  end

  MOT["7 × 达妙电机 @ CAN 1 Mbps"]

  CAM --> DET --> VB --> ORCH
  ORCH -- "/pick_place/run" --> MTC
  MTC --> MG
  MTC -- "JTC action" --> CTRL
  MG --> CTRL --> CM --> HW
  HW --> J --> B --> F --> S --> MOT
  LM -. "管理 5 个 lifecycle 节点" .-> ORCH
  LM -.-> DET
  LM -.-> VB
  LM -.-> MTC
```

**分层原则**：`dm_frames` 只搬字节、`dm_bus` 只管一条总线、`dm_joint` 只做单关节语义、插件只做
`ros2_control` 生命周期。换算（`direction / offset / scale`）**只在 `Joint` 里发生一次**，
上层永远拿关节侧单位（rad / m）。

---

## 五个关键设计决策

### 1. 控制模式不对时，电机「静默忽略」——所以必须 fail fast

达妙电机在 `CTRL_MODE` 不匹配时会**正常使能、正常回反馈、但不执行控制帧**。表现为
"控制器报成功，电机不动"，是最难排查的一类故障。

**做法**：`on_configure` 先读 `0x0A` → 不符就写 → 等 0.2 s → 回读确认 → 仍不符则
**拒绝启动**，而不是带着错模式使能。
（`dm_armx_hardware_interface.cpp` → `apply_control_modes()` / `check_control_modes()`）

### 2. 单圈绝对编码器必须做 2π 展开

夹爪和关节都是单圈绝对，重新上电/清零/拆装后绝对角会整体漂移整圈。若直接把 ±2π 之外的
电机角当关节角，就会出现"初始位姿对、一运动就废"，而且 JTC 报的是路径容差错误，
**看起来完全不像越界**。

**做法**：每个关节给一对电机侧区间 `unwrap_min / unwrap_max`，使能前选唯一分支；
窗口与 `offset` **必须同步平移**（改动 `offset` 却忘了平移窗口，就踩过这个问题）。

### 3. 启动顺序是依赖图，不是 `TimerAction`

早期用固定延时拉起 5 个节点，结果是"有时能起、有时起不来"，且失败时报错指向不明确。

**做法**：自研 `lifecycle_manager`——`preflight` 探针确认非 lifecycle 依赖（`/get_planning_scene`、
两个 JTC action、`/joint_states`、`/camera_info`）全部就绪后，再按依赖顺序 configure/activate；
运行期 1 Hz 健康轮询，节点掉线进 `DEGRADED`，退出时逆序 deactivate→cleanup。
退出码给 CI / 上层调度用（`0` 成功 / `3` 无稳定目标 / `4` MTC 失败 / `5` 服务消失）。

### 4. 视觉几何：与「顶面」求交，而不是中心高度

检测到的是方块**顶面**。若按中心高度 `z = size/2` 反投影，相机有约 11° 倾斜会引入
**5.2 mm 系统横向偏差**；改成与 `z = size` 平面求交后降到 **0.1 mm**，输出时再把 `z` 取 `size/2`。

另外方块 90° 对称，`-45.5°` 和 `+44.5°` 是等价解。**线性平均会算出 0°（错 45°）**，
因此 yaw 用 `4θ` 圆周平均。

### 5. 夹爪的力位混控：`effort` 是"力上限"，不是"力"

夹爪用 `CTRL_MODE=4`（0x300+ID），`i_des` 是电流上限。齿条静摩擦实测 ≈ 15 N，
力给小了会**帧完全正常、位置就是不动，且不报任何错**。参数是实测标定的
（`grip_force_default=45 N`、`current_per_force≈0.0009`），不是拍脑袋。

---

## 硬件与通信

| 部件 | 型号 / 规格 | 备注 |
|---|---|---|
| 关节 1–3 | 达妙 DM4340P | 档位 PMAX/VMAX/TMAX = 12.5 / 10 / 28（**与 4310 不同，用错差数倍且不报错**） |
| 关节 4–6 | 达妙 DM4310 | 档位 12.5 / 30 / 10，10:1 减速 |
| 夹爪 | DM4310 + 平行两指 + 交叉齿条 | `CTRL_MODE=4`，行程 0–50 mm，ESC_ID `0x7` |
| 适配器 | U2CAN（CDC-ACM `/dev/dm_can`） | 921600 bps；udev 规则固定设备名 |
| 相机 | USB Webcam 640×480 | 斜俯视安装，光轴与竖直约 11° |
| 结构 | 3D 打印 + 铝型材底座 | 桌面级，**无抱闸**，失能会掉落 |

```
主机 ──(串口 921600)── U2CAN ──(CAN 1 Mbps)──┬─ 关节 1..6（ID 1..6）
                                               └─ 夹爪（ID 0x7）
```

带宽粗算：7 台电机 @100 Hz ≈ 7×30 B 发 + 7×16 B 收 ≈ 322 B/周期，串口余量充足。

---

## 快速开始

> 需要真机（无仿真，见 Roadmap）。首次上电前请确认手臂有支撑、手边能断电。

```bash
# 0) 环境（pixi 锁定版本；进入时会自动 source install/setup.bash）
git clone --recurse-submodules <this-repo> && cd DMArmx_learning
pixi install
pixi shell

# 1) 构建（当前为复制安装，非 --symlink-install；改完 C++/xacro 必须重建）
colcon build

# 2) 设备名固定为 /dev/dm_can（插拔顺序无关）
sudo bash scripts/fix_ghost_ttyacm.sh

# 3) 硬件自检：只读角度，不使能、不发力
pixi run python src/test/read_motor_angles.py --ids 1,2,3,4,5,6

# 4) 臂栈：rsp + ros2_control + move_group + RViz
ros2 launch dm_armx_bringup dm_armx.launch.xml

# 5) 全链路：视觉 → 抓取 → 放置 → 回 home（lifecycle 编排）
ros2 launch dm_armx_visual_grasp pick_place_full.launch.py
```

**只看模型（无硬件）**：

```bash
pixi run urdf-demo        # 打开 RViz 显示 arm.urdf
```

**观察链路**：

```bash
ros2 lifecycle get /mtc_tutorial                    # active [3]
ros2 topic echo /lifecycle_manager/status --once    # latched：PREFLIGHT/ACTIVATING/ACTIVE/DONE
ros2 topic echo /pick_place/state                   # WAIT_TARGET/DISPATCHED/DONE
```

**排障速查**（完整清单见 [`PROJECT_STATUS.md`](PROJECT_STATUS.md) §7，27 条）：

| 现象 | 先查什么 |
|---|---|
| 发了轨迹不动 | `ros2 node list \| grep -c '^/controller_manager$'` 必须是 1；`fuser -v /dev/dm_can` |
| 改了 xacro 不生效 | 残留的 `robot_state_publisher` 在发旧 `/robot_description` |
| 电机报 `ERR=0xD` | 通讯看门狗锁存，**只能断电清**；别 `kill -9` 使能中的节点 |
| 夹爪不动也不报错 | 力小于齿条静摩擦（≈15 N）⇒ 堵转，看日志里 `力=` 是否恒定 |
| 相机没图 / 掉线 | `usb_camera_node` 设备缺失即退出（避免刷爆磁盘），先确认 `/dev/video*` |

---

## 实测指标

| 指标 | 数值 | 测法 |
|---|---|---|
| 控制频率 | 100 Hz | `update_rate`（`ros2_controllers.yaml`） |
| 关节到位误差 | < 1 mm | TF 实测 vs 目标 |
| 重力模型残差 | 2.795 → **0.572 N·m** RMS | 120 姿态辨识，留出集 0.633（未过拟合） |
| 摩擦（实测） | j1 0.23 / j2 0.34 / j3 0.43 N·m | 正反两遍同姿态 `effort` 差的一半 |
| 视觉定位复验 | 目标 vs 机械臂 TCP 实测偏差 < 5 mm | 探针复验，超 5 mm 脚本告警 |
| 视觉目标抖动 | xy 散布 < 3 mm | `/vision/target` |
| 像素→base 精度 | 0.4 mm | 合成图像 + 已知像素 |
| 全链路耗时 | 111 s / 次（18 段） | 服务返回计时 |
| detector 帧率 | 2 Hz（Fast DDS） / 27.7 Hz（CycloneDDS） | `ros2 topic hz` |
| **抓取成功率** | **待测** | `benchmark_pick.py`（Roadmap） |

> 所有数字都是从 `log/` 里的原始数据复算出来的，未做四舍五入包装。

---

## 目录结构

```
src/
├── dm_armx_hardware/       # 驱动层 + ros2_control 插件（唯一碰串口的包）
│   ├── dm_serial           串口：termios 非阻塞、TIOCEXCL 独占
│   ├── dm_frames           协议层纯函数：造帧/切帧/解码/寄存器
│   ├── dm_bus              一条总线：收发、反馈缓存、寄存器 I/O
│   ├── dm_joint            单关节语义：换算、软限位、2π 展开、使能
│   └── dm_armx_hardware_interface   ros2_control 生命周期 + read()/write()
├── dm_armx_description/    URDF / xacro / meshes / RViz
├── dm_armx_config/         MoveIt 配置 + 真机 ros2_control.xacro + SRDF
├── dm_armx_bringup/        顶层 launch + controller 配置
├── dm_armx_commander/      MoveIt 封装 + 夹爪 action server + MTC 任务
├── dm_armx_interfaces/     CubeInfo / CubesMsg / PoseCommand / GripperGrasp / PickPlace
├── dm_armx_lifecycle/      lifecycle_manager + readiness 探针库
├── dm_armx_visual_grasp/   vision_bridge + pick_place_orchestrator + launch
├── detector/               方柱检测（OpenCV，C++）
├── usb_camera/             V4L2 相机节点（C++）
├── test/                   标定 / 辨识 / 点动 / 复现脚本
└── moveit_calibration/     手眼标定（git submodule）
scripts/                    udev 修复、日志防爆、磁盘看护、相机安全启动
```

---

## 已知限制

诚实列出——这些是下一步工作的输入，不是"待修 bug 列表"：

| 限制 | 影响 | 计划 |
|---|---|---|
| **无仿真**，回归必须上真机 | 改一行代码也要上硬件验证 | Roadmap：`mock_components` + rosbag 回放做无硬件 CI |
| **无单元测试 / CI** | 协议层改动靠人工复验 | Roadmap：`dm_frames` 纯函数单测 + 与 Python 参考实现逐字节一致性 |
| **无实时性保证** | 100 Hz 跑在非实时线程，串口靠 500 µs 睡等 | Roadmap：epoll + 无锁环 + `SCHED_FIFO`，并量化抖动 |
| 固定平面 + 固定方块尺寸（3 cm） | 换物体/换高度即失效 | 升级为 PnP / 6D 位姿 |
| HSV 阈值检测，约 21 px | 光照一变就丢，远处更小 | 换学习型检测 + ONNX Runtime |
| `place` 高位松手（离桌 4 cm） | 放置精度一般 | 加下压段 |
| 失败不自动重试 | 一次贴边失败即停 | 加重试 + 失败分类统计 |
| 单圈绝对编码器会漂移 | 每次拆装/清零需重标 `offset` | 加入自动校验告警 |
| 桌面级结构，无抱闸 | 失能即掉落 | 非目标范围，明确标注 |

---

## 工程文档

这套项目真正的沉淀在 runbook 里（每一份都是真机踩出来的）：

| 文档 | 内容 |
|---|---|
| [`PROJECT_STATUS.md`](PROJECT_STATUS.md) | 进度、硬件参数表、27 条真机踩坑、重力辨识全过程 |
| [`手眼标定_runbook.md`](手眼标定_runbook.md) | 内参 + 手眼标定流程与精度判据 |
| [`手眼补偿法_runbook.md`](手眼补偿法_runbook.md) | 探针补偿：用机器人自己的 TCP 当标尺 |
| [`MTC抓取_runbook.md`](MTC抓取_runbook.md) | MTC 任务结构、逐段调试、失败码含义 |
| [`视觉抓取接入_plan.md`](视觉抓取接入_plan.md) | 视觉→抓取的决策记录、精度验证、全链路结果 |
| [`lifecycle_运维_runbook.md`](lifecycle_运维_runbook.md) | 编排状态机、卡住怎么查、怎么加新节点 |
| [`重力补偿调参手册.md`](重力补偿调参手册.md) | 辨识方法、示教参数对比、失效机理 |
| [`常用命令.md`](常用命令.md) | 日常命令速查 |

---

## Roadmap

按"落地价值"排序：

- [ ] **成功率与节拍压测**：9 宫格 × 6 角度 × N 轮自动抓放，输出成功率 / 失败分类 / 节拍分布
- [ ] **节拍优化**：111 s → 目标 < 60 s（合并 MTC 段、pre-grasp 降采样、IK 超时调参）
- [ ] **失败自恢复**：重检测 → 重抓 ≤ 2 次；夹爪闭合位置作为抓空判据
- [ ] **实时性改造**：串口 epoll + 无锁环形缓冲；控制线程 `SCHED_FIFO` + `mlockall` + 绑核；输出周期抖动直方图
- [ ] **测试与 CI**：`dm_frames` 单测（含与 Python 实现逐字节一致）、`vision_bridge` 几何 pytest、rosbag 回放全链路 smoke、GitHub Actions
- [ ] **仿真**：`mock_components/GenericSystem` 替身 + Gazebo，支持无硬件回归
- [ ] **感知升级**：ONNX Runtime + PnP/6D 位姿，支持多目标与遮挡
- [ ] **力控**：MIT 模式下的笛卡尔阻抗/导纳控制，测接触力稳态误差
- [ ] **总线抽象**：抽出驱动接口，支持 CANopen/CiA402 后端

---

## 角色与致谢

个人项目。**本人负责**：系统架构与分层设计、硬件选型与接线、`ros2_control` 集成与参数标定、
真机调试与故障归因、生命周期编排设计、视觉几何与精度验证、全部工程文档。

**构建于这些开源工作之上**：ROS 2 / `ros2_control` / MoveIt 2 / MoveIt Task Constructor /
[`moveit_calibration`](https://github.com/moveit/moveit_calibration) / `easy_handeye2` / OpenCV，
以及达妙官方 U2CAN 通信例程（`src/third_party/`）。各组件许可遵循其原始协议。

---

<sub>如果你在面试里看到这个仓库：欢迎直接问「为什么这么做」——每一层的取舍基本都有对应 runbook 记录。</sub>
