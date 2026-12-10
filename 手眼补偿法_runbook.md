# 手眼补偿法 Runbook（单点平移修正）

> 目的：用**人眼确认的接触点**量出当前手眼标定在抓取点的实际偏差 Δ，写出修正后的
> `T_base_cam`。适合“旋转已经对、只差平移”的情况。
>
> 不是全自动：最后“笔尖是否真的在码中心”由人眼确认；相机/桌面晃动会直接进 Δ。
>
> **2026-12-10 修订**：补齐了旧版缺的几条命令——起相机、接触后抬笔/回位、闭环复测、
> 把修正值同步进抓取链路（`visual_grasp.yaml`）。命令按本文顺序从头到尾即可跑通。

---

## 0. 原理（先看这段，避免循环论证）

当前标定 `C0`，相机 PnP 得到码中心 `p`（相机系）。如果只是让 MoveIt 按 `C0`
把笔尖送到 `C0·p`，记录到的 TCP `q ≈ C0·p`——这对数据天然满足 `q = C0·p`，
用它反解只会把 `C0` 原样解回来，修不了任何东西。

所以必须让 `q` 是**笔尖真正到达码中心时**的 TCP 位置，而“真正到达”由人眼确认。
拿到 Δ 后：

```
Δ = q_真实 − C0·p_marker
C_new = translate(Δ) · C0        （只改平移，旋转沿用 C0）
```

一个点只能估 3 个平移自由度；旋转/尺度误差需要 ≥3 个不共线点。本机误差主要是
常值平移，所以单点够用；换一个码位置后如果残差又变大，说明还有别的误差分量。

---

## 1. 开工前检查（Step 0，每次重做都做）

```bash
cd /home/ylnn/DMArmx_learning

# 1) 设备在不在：臂的 USB-CAN + 相机的 by-id，两个都要有
ls -l /dev/dm_can                    # udev 规则 99-dm-can.rules 给的稳定名
ls -l /dev/v4l/by-id/                # 应有 *-video-index0

# 2) 没有残留在跑的 ROS（有就先在前台 Ctrl-C；别 kill -9 使能中的 controller_manager）
pgrep -af 'ros2_control_node|move_group|usb_camera_node|rviz2|robot_state_publisher' || echo '干净'
pixi run ros2 node list | grep -c controller_manager || true    # 必须是 0

# 3) 备份上一轮的修正标定
[ -f ~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib ] && \
  cp -a ~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib \
        ~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib.bak.$(date +%F_%H%M)

# 4) 删掉旧的目标缓存（重要：--jog-only 会无条件相信它，包括里面的旧码中心）
rm -f log/handeye/pick_target.json
ls -l log/handeye/pick_target.json 2>/dev/null || echo '缓存已清'
```

| 项 | 要求 |
|---|---|
| 控制模式 | `dm_armx.launch.xml`（MoveIt + `arm_controller`，pos_vel） |
| IK / JTC | `/compute_ik` 服务、`/arm_controller/follow_joint_trajectory` 动作 |
| 相机 | `/image_raw`、`/camera_info`；`frame_id=camera_optical_frame`；内参 `ost.yaml` |
| 标定 | `dm_armx_handeye_fixed`（或你要修的 C） |
| TCP | `log/handeye/tcp.json`（笔尖） |
| 码 | id0 平贴桌面，在相机视野和臂可达范围内 |
| 笔 | 胶带绑紧，顶抓姿态；TCP 的常值误差会被 Δ 一起吸收 |

---

## 2. 启动（两个终端，顺序无所谓）

### 2.1 终端 A：机械臂

```bash
cd /home/ylnn/DMArmx_learning
pixi run ros2 launch dm_armx_bringup dm_armx.launch.xml
```

`/dev/dm_can` 不存在时（udev 没生效）先看 `ls -l /dev/ttyACM*`，再
`sudo bash scripts/fix_ghost_ttyacm.sh`；临时也能 `serial_port:=/dev/ttyACM0`。

### 2.2 终端 B：相机

**旧版 runbook 缺的就是这条**：`dm_armx.launch.xml` 不带相机，不单起相机
`/image_raw` 和 `/camera_info` 就不存在，Step 1 一定报 `image=missing`。

本机抓取链路用的是工作区自带的 `usb_camera` 节点（不是 `usb_cam`），它直接吃
by-id 的 `device_path`，绕开了 `usb_cam` 0.8.1 把 `../../videoN` 拼错的问题：

```bash
cd /home/ylnn/DMArmx_learning
CAM=/dev/v4l/by-id/usb-Generic_USB_Webcam_CN4700KU0001NP1110-video-index0
[ -e "$CAM" ] || CAM=$(ls /dev/v4l/by-id/*-video-index0 | head -1)
echo "相机: $CAM"

pixi run ros2 run usb_camera usb_camera_node --ros-args \
  -p device_path:=$CAM -p camera_index:=4 \
  -p camera_name:=camera \
  -p camera_info_url:=file:///home/ylnn/DMArmx_learning/ost.yaml \
  -p frame_width:=640 -p frame_height:=480 -p fps:=30.0
```

> 别同时开 `arm_viz.launch.py`（它内部也会起一个相机节点），两个相机节点会抢设备。

> **QoS**：`usb_camera_node` 用 `SensorDataQoS`（**best-effort**）发 `/image_raw` 和
> `/camera_info`。2026-12-10 之前 `marker_pick_probe.py` / `handeye_common.py` 用的是默认
> reliable 订阅，跟它不兼容——**一帧都收不到**，表现就是 `image=missing`，`--jog-only`
> 也会卡在启动。现已改成 `qos_profile_sensor_data`；换机器或从别处拷旧脚本时先
> `grep -n qos_profile_sensor_data` 确认，或用下面命令核对发布端：
>
> ```bash
> ros2 topic info -v /image_raw | grep Reliability      # 应为 BEST_EFFORT
> ```

### 2.3 三项检查（都正常再往下）

```bash
ros2 control list_controllers                 # arm_controller active
ros2 run tf2_ros tf2_echo base_link link6     # 连续输出，Ctrl-C 退
ros2 service list | grep compute_ik           # /compute_ik

ros2 topic hz /image_raw                      # ~30 Hz
ros2 topic echo /camera_info --once           # k / d 非空
```

---

## 3. 采集与修正

### Step 1：只识别，不动臂

先把臂摆到**不挡码**的观察位（折叠 home；home 看不见码就换 ready）：

```bash
pixi run ros2 run dm_armx_commander moveit --ros-args -p target:=home
```

然后：

```bash
pixi run python /home/ylnn/realsense_ws/scripts/handeye/marker_pick_probe.py \
  --dry-run --calib dm_armx_handeye_fixed
```

看三样：`码中心(base)`、`法向 n`、`抓取/悬停位姿`。`中心抖动` 应 <1 mm；
`side` 建议 ≥60 px（太小就把码挪近）。

> 报 `没检出 id0` 先别改参数：多半是臂挡着码，`target:=ready` 再试；还不行才是
> 光照 / marker-size / 码不在视野。

### Step 2：到码上方指定高度（会存目标缓存）

```bash
pixi run python /home/ylnn/realsense_ws/scripts/handeye/marker_pick_probe.py \
  --calib dm_armx_handeye_fixed \
  --move-only --approach 0.01 --speed 5
```

- `--approach 0.01`：笔尖停在码中心上方 **1 cm**；
- 从 `home` 出发这一跳跨度较大，第一次跑建议 `--speed 5`（更慢）并手放在**电源开关**上；
  笔尖如果朝桌面冲，直接断电（Ctrl-C 只停脚本，已下发的 JTC 轨迹会走完）；
- 到位后会打印 `到位 hover ... 误差 x.x mm`（脚本会等位姿稳定再读，误差 >5 mm 会警告）；
- 同时写 `log/handeye/pick_target.json`（码中心、目标位姿、t_tip、calib 名）。

确认缓存是**本次**生成的：

```bash
grep -o '"created": "[^"]*"' log/handeye/pick_target.json
```

> 如果从 `home` 一路 joint 插补到 1 cm 看着不放心（笔尖可能扫过桌面），先粗后细：
> `--move-only --approach 0.05` 只到 5 cm，再在 Step 3 的键盘里用 `e` 一档档降下去
> （脚本有“低于码面 2 cm”的保护，`e` 降不穿）。
> 报 `IK 失败` 就说明这一跳不可达/姿态超限，把 `--approach` 调大或换个码位置。

> 到 1 cm 后笔会挡住码，之后**不要再重新识别**；用 Step 3 的 `--jog-only`。

### Step 3：进键盘微调（单独终端，需要 TTY，相机保持运行）

```bash
cd /home/ylnn/DMArmx_learning
pixi run python /home/ylnn/realsense_ws/scripts/handeye/marker_pick_probe.py \
  --jog-only --out-dir /home/ylnn/DMArmx_learning/log/handeye
```

键位（码面坐标系，z 朝上）：

| 键 | 动作 |
|---|---|
| `a` / `d` | −x / +x |
| `w` / `s` | +y / −y |
| `q` / `e` | +z / −z（下降） |
| `[` / `]` | 步长减半 / 加倍（默认 0.5 mm，可到 0.1–2 mm） |
| `g` | 直接到抓取点（笔尖=码中心） |
| `h` | 回 1 cm 悬停点 |
| `r` | 记录当前偏差 Δ，写修正标定 |
| `ESC` | 退出 |

操作：默认步长就是 0.5 mm，想更细按 `[`；用 `a/d/w/s` 把笔尖对到码中心，`e`
慢慢下降直到笔尖轻触桌面，停稳，按 `r`。

> `--jog-only` 也要求相机活着（脚本启动时要等 `/image_raw` 和 `/camera_info`），
> 别把终端 B 关了。它不识别码，只读缓存，所以笔挡着码没关系。

### Step 4：记录

按 `r` 后输出：

```
记录：笔尖=(...)
Δ base   = (+x.x, +y.y, +z.z) mm
Δ 码面系 = (...)
修正后标定写入 ~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib
报告写入 log/handeye/pick_probe.json
```

同名文件会被**静默覆盖**（Step 0 已经备份过旧的了）。多按几次 `r` 会反复写同一个
文件，取最后一次的即可；想取平均就记下几次的 Δ 自己平均。

### Step 5：抬笔、退出、回位（旧版缺的一步）

笔尖还压在桌面上时**不要直接 ESC 再去 home**，joint 插补可能让笔沿桌面拖一段。
顺序：

1. 按 `h` 回 1 cm 悬停点；
2. 按 `]` 把步长加到 1–2 mm，连按 `q` 抬 1 cm 左右；
3. 按 `ESC` 退出键盘循环；
4. 终端里把臂收回折叠位：

```bash
pixi run ros2 run dm_armx_commander moveit --ros-args -p target:=home
```

5. 确认臂真的离开了（相机能看到码）：

```bash
ros2 run tf2_ros tf2_echo base_link link6      # 或直接看 image_raw 里有没有码
```

---

## 4. 验证（Step 6）

### 6a 快速看：新标定下的目标位姿

```bash
pixi run python /home/ylnn/realsense_ws/scripts/handeye/marker_pick_probe.py \
  --dry-run --calib dm_armx_handeye_fixed_corrected
```

修好后这里打印的 `抓取位姿` 应和你刚才**实际触碰**的位置基本一致（单点修正常值
平移，所以差异 ≈ 手感误差）。

### 6b 闭环复测（推荐，一次就能看出还有没有系统偏差）

用修正后的标定**再走一遍触碰**，看剩余 Δ。为了不让文件名叠成
`..._corrected_corrected.calib`，先复制成新基名 `dm_armx_handeye_v2`：

```bash
cp ~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib \
   ~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_v2.calib

pixi run python /home/ylnn/realsense_ws/scripts/handeye/marker_pick_probe.py \
  --calib dm_armx_handeye_v2 --move-only --approach 0.01 --speed 5
```

再开一个终端：

```bash
pixi run python /home/ylnn/realsense_ws/scripts/handeye/marker_pick_probe.py \
  --jog-only --out-dir /home/ylnn/DMArmx_learning/log/handeye
```

轻触 → `r`。判据：**|Δ| 应 <1–2 mm**（第一轮 `pick_probe.json` 里是 6–7 mm 量级，
修对了会明显掉下来）。

- 达标 → 收工，用 `_fixed_corrected`（或 `v2`）作为最终标定；
- 还有 3–10 mm 的固定方向偏差 → 再按一次 `r` 叠一轮（会写 `v2_corrected`），或检查
  是不是相机/桌面动过、TCP 变了；
- 换一个码位置后残差又变大 → 不是常值平移，要 ≥3 个不共线点重解
  （`handdrag_qc.py recompute`），单点法到头了。

### 6c 可选：手拖验证（多点 RMS）

```bash
pixi run python /home/ylnn/realsense_ws/scripts/handeye/handdrag_qc.py probe \
  --calib dm_armx_handeye_fixed_corrected \
  --tcp log/handeye/tcp.json --val-id 0 --marker-size 0.096 \
  --min-side 65 --out log/handeye/probe_results_corrected.json
```

按提示“指尖碰码中心→回车，移开→回车”，多点出 RMS。

---

## 5. 应用到抓取链路（Step 7，旧版完全没写的一步）

⚠️ **`vision_bridge` 不读 `.calib`**。抓取链路的手眼参数硬编码在
`src/dm_armx_visual_grasp/config/visual_grasp.yaml` 的
`he_translation` / `he_quaternion`，并由它发 `base_link → camera_optical_frame`
静态 TF。不同步这两行，抓取会继续用旧标定（旧版 runbook 只导出 YAML，所以“修完
还是老样子”）。

```bash
cd /home/ylnn/DMArmx_learning

# 先看会改什么
pixi run python scripts/apply_handeye_corrected.py \
  --calib dm_armx_handeye_fixed_corrected --dry-run

# 写进 src 那份
pixi run python scripts/apply_handeye_corrected.py \
  --calib dm_armx_handeye_fixed_corrected

# launch 读的是 install/ 下的副本：重建这个包（或加 --also-install 直接同步）
pixi run colcon build --packages-select dm_armx_visual_grasp
```

然后重启抓取链路并确认参数真的生效：

```bash
pixi run ros2 launch dm_armx_visual_grasp pick_place_full.launch.py execute:=false

# 另开终端
ros2 param get /vision_bridge he_translation     # 应等于新 translation
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
```

都对了再去掉 `execute:=false` 真跑。**改完 yaml 必须重起 `vision_bridge`**，
`ros2 param set` 改不动它内部的 `self.R_he`（只在启动时算一次）。

导出 4×4 / 四元数 / static TF（只作记录，抓取链路不用它）：

```bash
pixi run python /home/ylnn/realsense_ws/scripts/handeye/handdrag_qc.py dump \
  --name dm_armx_handeye_fixed_corrected --out log/handeye/T_base_cam_fixed_corrected.yaml
```

---

## 6. 参数表（`marker_pick_probe.py`）

| 参数 | 含义 | 默认 |
|---|---|---|
| `--calib` | 起始手眼标定名 | `dm_armx_handeye_fixed` |
| `--tcp` | 笔尖 TCP JSON | `log/handeye/tcp.json` |
| `--marker-id` | 码 id | 0 |
| `--marker-size` | 黑方块实测边长（m） | 0.096 |
| `--dict` | 字典 | `DICT_4X4_50` |
| `--base-frame` | 基座帧 | `base_link` |
| `--ee-frame` | IK/解算的末端帧 | `link6` |
| `--group` | MoveIt 组名 | `arm` |
| `--approach` | 悬停高度（沿码面法向，m） | 0.03 |
| `--step` | 键盘初始步长（m） | 0.0005 |
| `--speed` | JTC 到位时间（s） | 2.0 |
| `--dry-run` | 只识别+打印，不动臂 | 关 |
| `--move-only` | IK+JTC 到悬停点后退出，并存目标缓存 | 关 |
| `--jog-only` | 读 `pick_target.json` 直接进键盘微调；第一次按键从**当前位姿**算，不跳回缓存点 | 关 |
| `--out-dir` | 缓存/报告目录 | `log/handeye` |

脚本内部：

- 码中心：`T_base_marker = C · T_cam_marker`；
- 工具姿态：`z_tool = −n`（笔朝下），`x_tool` 取码面 x 轴并正交化；
- 抓取位姿：`p_tool = p_marker − R_tool · t_tip`（使笔尖落在码中心）；
- 悬停位姿：`p_hover = p_grasp + approach · n`；
- IK：`/compute_ik`，`ik_link_name=link6`，`avoid_collisions=False`；
- 运动：`/arm_controller/follow_joint_trajectory`，单点轨迹；
- 到位判定：等位姿连续 0.5 s 变化 <0.5 mm 再读（`arm_controller` 没配 constraints，JTC 不校验误差）。

⚠️ `--jog-only` 的优先级：缓存里的 `calib` / `t_tip` / `p_marker` / `T_hover` /
`T_grasp` **覆盖命令行**。所以 `--jog-only --calib xxx` 是无效的，想用新标定必须
重新 `--move-only` 生成缓存。

---

## 7. 产物

| 文件 | 内容 |
|---|---|
| `log/handeye/pick_target.json` | 码中心、`T_bm`、抓取/悬停位姿、t_tip、calib 名（**每次 --move-only 覆盖**） |
| `log/handeye/pick_probe.json` | Δ（base/码面）、C_old、C_new、码中心、t_tip（**每次 r 覆盖**） |
| `~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_fixed_corrected.calib` | 修正后的标定 |
| `~/.ros2/easy_handeye2/calibrations/*.calib.bak.*` | Step 0 备份的旧修正标定 |
| `~/.ros2/easy_handeye2/calibrations/dm_armx_handeye_v2[_corrected].calib` | 闭环复测那一轮的标定（可选） |
| `log/handeye/T_base_cam_fixed_corrected.yaml` | 用 `dump` 导出的记录（可选） |
| `src/dm_armx_visual_grasp/config/visual_grasp.yaml` | **抓取链路真正在用的** he_translation / he_quaternion（Step 7 同步） |

---

## 8. 误差与限制

- **一个点只修平移**：`C_new = translate(Δ)·C`，旋转不变。若换位置后残差变大，需要
  至少 3 个不共线点做刚体/直接重解。
- **TCP 误差会被吸收**：如果后续都保持同一个顶抓姿态，笔尖 TCP 的常值误差会进入 Δ；
  换工具/换姿态后要重测。
- **相机/桌面晃动**：脚本用 10 帧平均并打印 `中心抖动`；晃动 >1 mm 时 Δ 本身就有
  1 mm 级噪声。多按几次 `r` 取平均更稳。
- **JTC 不校验到位**：`arm_controller` 没有 constraints，走完轨迹就报 success。脚本
  自己等稳定并打印误差，>5 mm 要停下来查限位/跟踪。
- **标定名会累积后缀**：从 `..._corrected.calib` 再按 `r` 会写出
  `..._corrected_corrected.calib`。每轮都从干净的基名开始（`cp` 成 `_v2`）。
- **抓取链路用的是 yaml 不是 calib**：只改 `.calib` 不改 `visual_grasp.yaml` = 没改。
- **install/ 是副本不是软链**：只改 `src/.../visual_grasp.yaml` 不重建，launch 读到的还是旧值。

---

## 9. 故障排查

| 现象 | 原因 | 处理 |
|---|---|---|
| `没检出 id0` | 笔挡住码 / 臂挡着 / 码不在视野 / 光照 | 先把臂退回折叠位（`commander moveit target:=home`，不行换 `ready`） |
| `image=missing` 或 `等待超时 image=missing` | 相机没起 / 已掉线（`usb_camera_node` 掉线即退出） / 在 `--jog-only` 时把相机终端关了 | 重起终端 B 的相机命令 |
| 相机明明在跑，脚本仍报 `image=missing`；日志有 `New subscription ... incompatible QoS ... RELIABILITY` | QoS 不匹配：`usb_camera` 发 best-effort，旧脚本按 reliable 订阅 → 一帧不收 | 2026-12-10 已把 `marker_pick_probe.py` / `handeye_common.py` 的 image、camera_info 订阅改成 `qos_profile_sensor_data`；被旧脚本覆盖回去就用 `ros2 topic info -v /image_raw` 核对 |
| `/dev/dm_can` 不存在 | udev 没生效 / 适配器没插好 | `sudo bash scripts/fix_ghost_ttyacm.sh`，或 `serial_port:=/dev/ttyACM0` |
| 到位误差几十 mm | JTC 刚结束时读到旧 TF | 已改成等稳定再读；仍大则查关节限位/跟踪 |
| `IK 失败` | 目标不可达/姿态超出限位 | 把 `--approach` 调大、或换一个码位置 |
| `/compute_ik` 不存在 | 没起 `dm_armx`（当前是 `test_mit`） | 切到 `dm_armx.launch.xml` |
| 按 `--jog-only` 一按就跑到别处 / Δ 离谱 | `pick_target.json` 是上一次会话的旧码中心 | 删缓存，重跑 `--move-only`；用 `created` 核对 |
| 出了 `..._corrected_corrected.calib` | 从 corrected 起又按了 `r` | `cp` 成 `_v2` 再用，别在 corrected 上继续叠 |
| 修完抓取还是老样子 | 只改了 `.calib`，`vision_bridge` 读的是 `visual_grasp.yaml`；或只改了 src 没重建 install | 跑 Step 7 的 `apply_handeye_corrected.py` + `colcon build`，重起链路 |
| `ros2 param get /vision_bridge he_translation` 还是旧值 | `vision_bridge` 没重起（参数只在启动时读） | 重起 `pick_place_full.launch.py` |
| 串口变成 `ttyACM1` | USB 重新枚举 / ModemManager 探测 | 用 by-id；`fix_ghost_ttyacm.sh`；必要时直插 USB 口 |
| `ERR=13` 通讯丢失 | 锁存错误 | **断电再上电**，软件清不掉 |
| `usb_cam` 打不开 by-id | 0.8.1 把 `../../videoN` 拼错 | 用 `usb_camera` 节点（本文 §2.2）；或 `CAM=$(readlink -f /dev/v4l/by-id/...-video-index0)` 再传 |
| 夹爪读数 `-0.0525` | 单圈绝对编码器差整圈 | 已加 2π 展开；看启动日志 `2π 展开 ...` |
| joint6 超 ±3.14 | 姿态压到限位 | 手动摆回范围内再上电/起 hover |

---

## 10. 与旧版（2026-11-12）流程的差异

补齐的命令：

1. **§1 Step 0**：设备/串口/残留进程检查、旧标定备份、**删旧 `pick_target.json`**；
2. **§2.2 起相机**：旧版只在故障排查里提 `usb_cam`，主流程没有这条，Step 1 必失败；
3. **§3 Step 5 抬笔回位**：碰完桌面的笔先 `h`+`q` 抬起再 ESC，再 `commander moveit
   target:=home`（旧版 §5 只说“先把臂移开”，没给命令）；
4. **§4 Step 6b 闭环复测**：用修正后的标定再触一次，用剩余 Δ 判断修没修对
   （旧版只能看“应该接近 0”，没有可执行的复核）；
5. **§5 Step 7 应用到抓取链路**：新增 `scripts/apply_handeye_corrected.py`，把修正值
   同步进 `visual_grasp.yaml`（旧版以为 `dump` 出来的 YAML 会被抓取链路读取，实际不会）；
6. **§9** 新增几行实测坑：旧缓存、`_corrected_corrected` 后缀、yaml/install 副本、
   `vision_bridge` 参数只在启动时读；
7. **QoS 修复（2026-12-10）**：`usb_camera` 是 best-effort 发布，旧的
   `marker_pick_probe.py` / `handeye_common.py` 用 reliable 订阅，一帧都收不到（Step 1
   会误报“没起相机”）。两个脚本的 `/image_raw`、`/camera_info` 订阅已改为
   `qos_profile_sensor_data`。
