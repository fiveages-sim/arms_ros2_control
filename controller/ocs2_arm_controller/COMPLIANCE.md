# COMPLIANCE 力位混合控制

OCS2 控制器 **COMPLIANCE** 状态：6 自由度笛卡尔混合控制，每位可独立选 **位控 (S=0)** 或 **力控 (S=1)**。

```
位控：v = K · (target − current)           → 逆解（QP/DLS）映射到关节
力控：v = (F_des − F_meas + I_err) / D   → 逆解（QP/DLS）映射到关节
```

**进入**：HOLD 下 `fsm_command=5`（RViz **COMPLIANCE** 按钮）  
**退出**：`fsm_command=2`（**HOLD** 按钮）

> 同一实现也部署在 `ocs2_wbc_controller`（全身模式，`joints` 含腰部）；
> 参数分别写在 `compliance.yaml` 的 `ocs2_arm_controller:` / `ocs2_wbc_controller:` 段。

---

## 快速上手

### 1. 进入并零力校准

```bash
ros2 topic pub /fsm_command std_msgs/msg/Int32 "data: 5" -1
```

若此前尚未清零，首次进入时会自动校准：手臂静止约 10 s（`compliance_zero_cal_duration`），
日志出现 `zero_cal done` 后力控可用。已在其他模式清零的结果会直接沿用。
状态可通过 `/compliance_force_status` 的 `zero_cal_done` 或 Panel 状态栏确认。

### 2. 发送位姿目标（S=0 轴）

- **RViz**：拖拽交互 marker
- **Topic**：
  ```bash
  ros2 topic pub /left_target geometry_msgs/msg/Pose \
    '{position: {x: 0.5, y: 0.3, z: 0.8}, orientation: {x: 0, y: 0, z: 0, w: 1}}' -1
  ```
  右臂：`/right_target`；带坐标系：`/left_target/stamped`

### 2b. 连续路径（`compliance_path`，控制器本地规划 + 速度前馈）

点列（4 个角点即可）作为**一条**消息下发，控制器自己圆角、排时间、按时间回放，
并把解析出的目标速度作为位控轴前馈（`v = v_ff + K·Δx + I`，力控轴不参与）。

```
/<side>_compliance_path      arms_ros2_control_msgs/CompliancePath     reliable, depth 1
```

| 字段 | 含义 |
|------|------|
| `header.frame_id` | 角点坐标系（与 `*_target/stamped` 同一套 TF 语义，内部转到 `compliance_teleop_base_frame`） |
| `points` | 每点 7 个：`x,y,z,qx,qy,qz,qw`（m / 四元数） |
| `blend_radius` | 圆角半径 [m]，0 = 不圆角 |
| `speed` / `accel` | 轨迹速度 / 切向加减速 [m/s, m/s²]，都必须 > 0 |
| `lat_accel` | 圆角向心加速度上限 [m/s²]，实际速度 = `min(speed, √(lat_accel·r))`；0 = 不限 |
| `closed` / `loops` | 是否闭合回路 / 循环趟数。**开链路径按往返执行**：第 2 趟反向走回，奇数趟停在末端、偶数趟回到起点 |

行为：

1. 收到即取消该臂正在回放的路径，从**当前 TCP 直线入段**到路径起点（同一条速度曲线）；
2. 按时间参数化回放，中途不做逐点到位判定；`/<side>_current_target` 每周期就是路径目标；
3. 走完 `loops` 趟停在终点并保持该目标；
4. **抢占**：该臂任何 `/left_target`、`/left_target/stamped` 目标、柔顺轴切换、
   退出 COMPLIANCE，都会立即取消路径；
5. **跟不上守卫**：目标超前实测超限并持续 0.5 s → 停回放，目标就地停在当前实测位姿
   （不再向外推），日志给出 `COMPLIANCE path: ... aborted`。
   阈值随规划加速度放宽：`max(20 mm, 0.10 s × a)` —— 闭环在加速段的固有滞后
   ≈ `τe·a`（`τe = 38.3 ms`），固定 20 mm 会把正常加速误判成“跟不上”；
6. **时钟回跳**（sim time 重置 / NTP 校时）→ 直接取消回放并就地保持，
   绝不用“钳到 0”处理（那等于把目标瞬移回路径起点）。

**顶点 dwell**：`compliance_path_corner_dwell`（默认 `0`，w2 配 `0.1 s`）只在
`blend_radius=0` 时生效。每段目标到达顶点后保持不动 `dwell` 秒，再走下一段；
给位置环时间收敛，避免“目标已切到下一段、实际还没到顶点”造成的切角。
它不是位置环延迟（`τe≈38 ms`），而是让顶点残余误差衰减：`t ≈ 0.16·ln(e0/ε)`。
建议从 `0.05~0.2 s` 起调，按实测顶点误差决定；0.3 s 只在残余误差较大、
容差很严时才需要。`blend_radius>0` 或 `duration>0` 时忽略。适合涂胶等需要
精确过点的场景；停角期间胶阀流量需按工艺配合，避免堆胶。

**doubleS（7 段式 S 曲线）**：`compliance_path_jerk`（默认 `0`，w2 配 `2.0 m/s³`）同样只在
`blend_radius=0` 时生效。`>0` 时每段用 7 段式 S 曲线替换梯形曲线，段首段尾
**速度、加速度都为 0**，因此顶点处换向发生在零速、零加速度状态——加速度不会阶跃。
梯形曲线虽然速度也是 C0，但起停加速度从 0 直接跳到 `accel`，这个阶跃会通过
非完全垂直于工件表面的力控轴耦合进法向力。`0` = 保持旧的梯形曲线。
结构与 `lina_planning` 的 `Doubles` / `DoublesWithZeroBoundaryOfVelAndAcc` 相同
（jerk→恒加速→jerk→匀速→jerk→恒减速→jerk）；只在段太短、达不到 `accel` 平台时
才退化成三角加速度（此时峰值加速度 `< accel`，仍满足 jerk 限制）。
`blend_radius>0` 或 `duration>0` 时忽略。建议 `0.5~2.0 m/s³`：太小会让每段
明显变慢（`accel/jerk` 是加速度爬升时间，2.0 配 `accel=0.1` 即 50 ms），
太大则退化回梯形。与 `compliance_path_corner_dwell` 配合使用时，
dwell 从 S 曲线结束时（速度、加速度均为 0）开始计时。

规划失败（角点数/长度/参数非法）会打 `ERROR` 并**不**执行，不会留下半条轨迹。

以下三种情况也会被拒绝（日志给出具体原因）：

- `speed`/`accel` 与 `duration` 同时缺省；
- `duration` 反解出的速度超过 `compliance_hybrid_cart_vmax` 的平移上限
  （默认 0.15 m/s）——前馈是开环量，规划速度必须与 QP 实际执行速度一致，
  **不能事后再夹**，所以直接拒绝并告诉你最快能多短；
- `blend_radius > 0` 且 `closed = false` 且 `loops > 1`：整条一条梯形在圈边界
  速度不为 0，无法平滑掉头（旧实现会瞬移回起点）。

```bash
# 4 个角点 + 15 mm 圆角 + 30 mm/s，走 5 趟
python3 scripts/run_force_xy_path.py --execute --path-msg --loops 5 \
    --config ~/configs/hybrid_force_left_config.json

# 只发一条消息（不跑脚本）：points 是 7×N
ros2 topic pub --once /left_compliance_path arms_ros2_control_msgs/msg/CompliancePath \
  "{header: {frame_id: arm_base}, points: [0.6,0.3,-0.18,0,0,0,1, 0.8,0.3,-0.18,0,0,0,1,
                                      0.8,0.45,-0.18,0,0,0,1, 0.6,0.45,-0.18,0,0,0,1],
    blend_radius: 0.015, speed: 0.03, accel: 0.1, lat_accel: 0.2, closed: true, loops: 5}"
```

> 前端脚本另有 `--smooth`：由**脚本**按 100 Hz 流式发目标（控制器只做 P 跟踪，恒速段
> 有 `v/K` 滞后）。`--path-msg` 把时间和前馈放进控制器，形状精度更高且不受通信抖动影响。

### 3. 设置力控轴与目标力（S=1 轴）

```bash
# X 轴力控 5 N，其余位控
ros2 param set /ocs2_arm_controller compliance_task_selection "[1,0,0,0,0,0]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint "[5.0,0.0,0.0,0.0,0.0,0.0]"
```

或在 RViz **ComplianceForcePanel** 编辑后点 **应用设定**。参数每控制周期重读，**即时生效**。

### 4. 退出

```bash
ros2 topic pub /fsm_command std_msgs/msg/Int32 "data: 2" -1
```

---

## RViz ComplianceForcePanel

预置于 `demo_ocs2.rviz` / `splitbody.rviz` / `fullbody.rviz` / `demo.rviz`。  
未显示：**Panels → Add Panel → ComplianceForcePanel**。

| 列 | 含义 | 写 | 读 |
|----|------|----|----|
| 力控 | S=1 力控 / S=0 位控 | `compliance_task_selection` | `task_selection[i]` |
| F_des | 目标力 [N/Nm] | `compliance_force_setpoint` | `force_setpoint[i]` |
| F_meas L/R | 左/右臂实测力 | — | `force_measured_left/right[i]` |
| err L | F_des − F_meas（左） | — | Panel 本地计算 |

轴序：`[Fx, Fy, Fz, Mx, My, Mz]`，坐标系 `header.frame_id`（默认 `base_link`）。

面板下方的 **曲面贴合** 分组控制贴合外环（见下节），与力控轴共用同一个 **应用设定** 按钮：

| 控件 | 含义 | 写 | 读 |
|------|------|----|----|
| 启用贴合外环 | 力矩驱动的目标姿态偏置 | `compliance_align_enable` | `align_enabled` |
| 最大偏置角 | 可纠正的最大倾角 [°]（默认 15） | `compliance_align_max` [rad] | `align_max` |
| 回中速率 | 失去接触后的回中速率 [1/s] | `compliance_align_release` | `align_release` |
| 绕接触点旋转 (RCC) | 转动中心取接触点估计 | `compliance_align_rcc` | `align_rcc` |
| 实测偏置 L/R | 当前让位角 [°]（绿色正常 / 红色 = 已顶到上限） | — | `align_bias_left/right` |

悬停「实测偏置」可看到轴角向量；分组下方提示行会在旋转轴仍为力控（S=1）时变红警告。
`|偏置|` 显示为红色表示环境一直在推、贴合不到位（同诊断日志的 `align` 字段）。

OCS2FSMPanel 在 COMPLIANCE 下还提供 **软/中/硬** 刚度预设（写 `compliance_hybrid_*` 参数）。

---

## 辨识功能

RViz **ComplianceForcePanel** 将底层位置环／接触链路辨识和末端负载辨识放在两个标签中。
当前分支的位置环辨识只有面板客户端，尚无对应服务端；负载辨识可直接使用。
未显示面板时通过 **Panels → Add Panel → ComplianceForcePanel** 添加。

### 末端负载：面板操作

安装关系：**机械臂 → 六维力／力矩传感器 → 末端负载**。
辨识传感器下游工具、夹具和工件的总质量、传感器坐标系重心以及原始六维读数的常值零偏；
不辨识机械臂自身动力学或负载惯量张量，也不会自动修改控制器／硬件参数。

1. 进入 COMPLIANCE，取消六个「力控」勾选并应用，令 `S=[0,0,0,0,0,0]`。
2. 打开「末端负载辨识」，选择左／右臂，确认原始 FT 话题、关节反馈话题和重力参考系。
   面板自动读取控制器中所选臂的全部关节，用于检查停稳，无需手动输入关节名；读取不到时不能开始。
3. 点击「开始负载辨识」，选择保存目录。
4. 通过 COMPLIANCE 目标位姿／交互 marker 调整姿态，静止且末端无接触后点击「采集当前姿态」。
   至少采集 6 个姿态，默认 9 个，需绕两个不同轴倾斜；仅绕重力方向旋转不足以辨识完整重心。
5. 采完自动拟合并显示结果。「停止采样」或关闭面板会结束采集，保留已完成姿态的数据。

进入 COMPLIANCE 不会自动切成全位控：默认 `S=[1,0,0,0,0,0]`，Fx 仍是力控。
需取消全部「力控」勾选并点击「应用设定」，等控制器回读为全 0 后再开始。
这里的六轴指 Fx/Fy/Fz/Mx/My/Mz，与机械臂关节数无关。
启动失败时，面板会区分状态缺失／超时、其他辨识运行和 S 未归零，并显示控制器实际 S 值。

面板采样不发送运动或 FSM 指令。退出 COMPLIANCE、状态超过 0.5 s 未更新、启用力控轴，
或状态报告其他辨识正在运行时，采集会中止。停止采样不会停止外部运动；需要保持机械臂时使用 HOLD。

输入应为未经工具重力补偿的 `WrenchStamped`（力 N、力矩 N·m），不要使用 `wrench_filtered`。
`frame_id` 必须对应传感器实际轴方向及力矩原点；时间戳须与关节状态、TF 使用相同时钟。
工具按每条力消息的时间查询 TF，将参考系中的重力转到传感器系；面板默认重力沿参考系 -Z。
采样期间负载组成和内部构型保持不变，不接触环境、不重新清零传感器，并避免线缆拉扯。

### 命令行与自动姿态

工具随 `ocs2_arm_controller` 安装；`collect` 为回车触发的手动采样，`fit` 为离线拟合，
`make-plan` 生成候选姿态，`run` 执行计划。各命令参数可用 `--help` 查看。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run ocs2_arm_controller identify_payload.py --help

# 用实际关节名替换 joint1…joint7；生成计划时不会运动
ros2 run ocs2_arm_controller identify_payload.py make-plan \
  --motion-backend arms \
  --joints joint1 joint2 joint3 joint4 joint5 joint6 joint7 \
  --sweep-joints joint5 joint6 --angle-deg 15 \
  --wrench-topic /left_ft_broadcaster/wrench --gravity-frame world \
  --output payload_poses.yaml

# 先检查计划；不带 --execute 只校验文件
ros2 run ocs2_arm_controller identify_payload.py run --plan payload_poses.yaml
ros2 run ocs2_arm_controller identify_payload.py run --plan payload_poses.yaml \
  --execute --output-dir payload_run01

# 可对保存的原始数据重新拟合
ros2 run ocs2_arm_controller identify_payload.py fit \
  --input payload_run01/samples.csv --output payload_refit.yaml
```

`arms` 使用本仓库 MOVEJ：HOLD → MOVEJ → HOLD；这是独立于面板采样的自动运动流程。
标准轨迹控制器可改用 `--motion-backend follow_joint_trajectory --trajectory-action <action名称>`，
异常时取消本工具发起的轨迹。普通 `collect` 不依赖 FSM；`fit` 可直接运行 Python 脚本，无需 ROS。
自动计划不包含碰撞检查，执行前需检查起点、所有目标及中间路径。结束后不自动返回起点。

计划 YAML 可调整采样与运动阈值，主要默认值如下：

| 参数 | 默认值与含义 |
|---|---|
| `move_seconds` / `max_velocity` | 5 s / 0.15 rad/s；轨迹请求值，实际执行由控制器决定 |
| `max_step_rad` / `position_tolerance` | 0.7 rad 最大相邻关节变化 / 0.02 rad 到位容差 |
| `still_velocity` / `settle_seconds` | 实测速度 ≤0.01 rad/s，持续静止 1.5 s |
| `sample_seconds` / `min_samples` | 每姿态采样 2 s，至少 30 条有效数据 |
| `data_timeout` / `wait_timeout` | 数据新鲜度 0.5 s / 就绪及到位等待 30 s |
| `max_force_std` / `max_torque_std` | 单姿态三轴标准差范数上限 0.5 N / 0.05 N·m |
| `max_force_rms` / `max_torque_rms` | 拟合残差向量 RMS 上限 0.5 N / 0.05 N·m |
| `max_condition` | 归一化拟合矩阵条件数上限 1000，过大表示姿态多样性不足 |

### 输出与应用

每次使用新目录，保存 `plan.yaml`、`samples.csv`、`result.yaml`；失败时另存 `failure.txt`。
每个姿态通过检查后才写入 CSV。结果包括 `mass_kg`、`center_of_mass_m/mm`、
`force_bias_N`、`torque_bias_Nm`、`wrench_sign`、残差和条件数。
`valid: true` 仅表示数据通过当前模型的残差检查，不是精度认证。
姿态不足、秩不足或质量低于 1 g 时拒绝估算；残差超限时保存 `valid: false` 并报错。

各姿态先求均值，再等权拟合 `F = sign·m·g + bias_F`、`T = sign·(m·c) × g + bias_T`，
其中 `×` 为叉乘，`c` 是传感器原点到重心的向量；力与力矩须采用一致的符号约定。
若硬件参数使用法兰坐标系，先转换 `c_flange = R_flange_sensor·c_sensor + p_flange_sensor`，
并核对 m/mm 单位。静态结果不能直接替代厂商要求的完整 10 维动力学参数。

---

## 接口

### 写入（动态参数）

节点：`/ocs2_arm_controller`

| 参数 | 类型 | 默认 | 说明 |
|------|------|------|------|
| `compliance_task_selection` | `float64[6]` | `[1,0,0,0,0,0]` | 1=力控，0=位控 |
| `compliance_force_setpoint` | `float64[6]` | 全 0 | 目标力，仅 S=1 轴生效；力各轴 ±20 N，力矩各轴 ±5 N·m |

任一目标分量超限，`ros2 param set` 会返回失败并说明轴、数值和允许范围，整组目标保留原值。
参数服务返回 `successful=false`，终端输出 `Setting parameter failed`；本机 ROS CLI 此时退出码仍为 0，
自动化脚本应检查参数服务响应，不能仅依赖命令退出码。
边界值允许；NaN、无穷值、错误类型或非 6 维数组会被拒绝，即使该轴当前未启用力控。
启动 YAML 中的目标也进行相同检查，超限会导致控制器初始化失败。面板使用控制器发布的相同范围。
这是目标值校验，不包含实测接触力超限停机逻辑。

```bash
# Fx=21 N 超过 20 N，返回失败，原目标不变
ros2 param set /ocs2_arm_controller compliance_force_setpoint "[21.0,0.0,0.0,0.0,0.0,0.0]"
```

```bash
ros2 param get /ocs2_arm_controller compliance_task_selection
ros2 param list /ocs2_arm_controller | grep compliance
```

### 读取（话题）

| 话题 | 类型 | 频率 |
|------|------|------|
| `/compliance_force_status` | `arms_ros2_control_msgs/ComplianceForceStatus` | ~20 Hz（仅 COMPLIANCE） |
| `/left_current_pose`、`/left_current_target` | `geometry_msgs/PoseStamped` | 每控制周期（路径回放时 `current_target` 就是路径目标） |

```yaml
std_msgs/Header header
float64[6] task_selection
float64[6] force_setpoint
float64[6] force_measured_left    # 已含 force_feedback_sign
float64[6] force_measured_right
bool left_ft_active / right_ft_active
bool zero_cal_done
float64 force_feedback_sign       # 默认 -1.0
bool align_enabled                # 曲面贴合外环开关
float64 align_max / align_release
bool align_rcc
float64[3] align_bias_left        # 左臂当前让位角（轴角向量，base 系）
float64[3] align_bias_right
```

```bash
ros2 topic echo /compliance_force_status
ros2 interface show arms_ros2_control_msgs/msg/ComplianceForceStatus
```

### FT 原始输入

| 侧 | 原始输入 | 重力补偿 + 零偏清除输出 |
|----|----------|--------------------------|
| 左 | `/left_ft_broadcaster/wrench` | `/left_ft_broadcaster/wrench_filtered` |
| 右 | `/right_ft_broadcaster/wrench` | `/right_ft_broadcaster/wrench_filtered` |

`wrench_filtered` 保持传感器原始 `frame_id`，数值为：

```text
原始传感器读数 - 工具重力力/力矩 - 静止清零残余偏置
```

控制器激活期间在所有 FSM 状态中持续发布；尚未完成静止清零时，
零偏项为 0。若 broadcaster 自身配置了 filter chain，不要再让它发布同名
`wrench_filtered`，避免同一话题出现两个数据源。

### 手动清零

控制器激活后，在任意 FSM 模式（包括 HOLD / HOME / MOVEJ / OCS2 等非 COMPLIANCE 模式）
均可在 RViz Compliance Force Panel 点击「传感器清零」，或调用：

```bash
ros2 service call /compliance_zero_wrench std_srvs/srv/Trigger '{}'
```

清零使用 `compliance_zero_cal_duration` 配置的静止采样时间。采样期间保持机械臂静止、末端无接触；
服务返回成功表示已接受清零请求，完成时日志输出 `zero_cal done`。清零不会切换当前控制模式；
COMPLIANCE 力控轴在新零偏标定完成前保持禁用。校准过程与零偏结果跨模式保留，
进入 COMPLIANCE 时不会覆盖已完成的清零；未请求过清零时，首次进入 COMPLIANCE 会自动启动校准。

`config/robot.local.yaml` 中 `hardware.left_ft` / `right_ft` 为 `none` 时，该侧 broadcaster 不启动。

---

## 参数表

### 混合选择与位控（S=0）

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_task_selection` | `[1,0,0,0,0,0]` | 6 轴 S 矩阵 |
| `compliance_hybrid_pos_stiffness` | `[20,20,20,10,10,10]` | 位控 K [1/s]；启用伺服守卫时，实际 `K/(1+D)` 受外环速率上限约束；仅检查 K·dt 不能判断含延迟系统的稳定性 |
| `compliance_hybrid_pos_damping` | `[0,0,0,0,0,0]` | 位控阻尼 |
| `compliance_hybrid_pos_vel_damping` | `0.0` | 基于上周期指令速度的实验性阻尼；指令速度不等于实测速度，默认关闭 |
| `compliance_hybrid_pos_accel_ramp` | `0.0` | 位控轴速度斜坡时间 [s]；平移/旋转组分别共享一个缩放量以保持方向，可在机器人 `compliance.yaml` 中启用 |
| `compliance_hybrid_pos_jerk_tau` | `0.0` | 拐角圆滑时间常数 τ [s]：jerk 上界 ≈ 2·vmax/(T·τ)，与加速度（T）解耦可调；0 = 自动取 T/3 |
| `compliance_path_corner_dwell` | `0.0` | `blend_radius=0` 时每个顶点的停留时间 [s]；0 = 关闭。让实际位置收敛后再切段，避免切角 |
| `compliance_path_jerk` | `0.0` | `blend_radius=0` 时的 jerk 上限 [m/s³]；`>0` 用 doubleS（7 段式），段首段尾 `v=a=0`，顶点换向无加速度阶跃。0 = 梯形曲线 |
| `compliance_hybrid_cart_vmax` | `[0.15,…,0.6]` | 笛卡尔速度上限 [m/s, rad/s] |

### 力控（S=1）

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_force_setpoint` | 全 0 | 目标力 [N, Nm] |
| `compliance_hybrid_force_damping` | `[5000,…,250]` | 力控 D；越大则同一误差下速度越小。启用伺服守卫时，实际 D 不低于 `stiffness_bound / outer_rate` |
| `compliance_hybrid_force_pos_stiffness` | 全 0 | 力控轴上的回弹（位控）刚度 [1/s]：`v -= K·行程`。0 = 纯导纳（现状：无恢复力，误差追不上时会漂到行程限位后停住）；旋转力控轴设 `0.5~2.0` 可稳定在有限偏置并在误差消失后回中 |
| `compliance_hybrid_force_realize_tol` | `0.25` | 响应守卫：实测/指令行程比低于此值视为"未实现"（设 `0` 关闭守卫） |
| `compliance_hybrid_force_stall_time` | `0.2` | 响应守卫：持续多久确认停滞 [s] |
| `compliance_hybrid_force_stall_release` | `1.0` | 响应守卫：确认停滞后的虚拟位移回退速率 [1/s]（决定重试节奏，≈ln(200)/该值 秒） |
| `compliance_hybrid_force_ki` | `2.0` | 积分增益，消重力残余 |
| `compliance_hybrid_force_ki_max` | `10.0` | 积分上限 |
| `compliance_hybrid_force_ki_leak` | `0.5` | 积分泄漏 [1/s]；拖拽振荡时调大（0.5–1.5） |
| `compliance_hybrid_force_deadband` | `0.5` | 力误差死区 |
| `compliance_hybrid_force_contact_eps` | `0.0`（关闭） | 接触门控阈值 [N]/[Nm]。>0 时，自由段清零力积分；滤波力超过阈值后进入接触导纳，退出门限为 0.6·eps。主动接近物体时应启用；它解决自由段积分充能，底层位置指令积压另由伺服守卫限制。阈值需高于噪声且低于目标接触力，力与力矩须分别核对量纲 |
| `compliance_hybrid_force_approach_vel` | `0.0`（关闭） | 自由段接近速度的请求值；`0` 退回 `f_eff/D`。启用伺服守卫后，两种请求都受力增长预算和指令领先量限制，实际可能低于该值；旋转轴使用时须按 rad/s 核对 |
| `compliance_force_feedback_sign` | `-1.0` | 力方向反了改为 `1.0` |
| `compliance_force_vel_lpf_alpha` | `0.3` | 500 Hz 基准的导纳速度 EMA，按实际 dt 精确换算极点。调小会增加延迟；启用伺服守卫时，减速、归零和反向不保留旧的推进速度 |
| `compliance_hybrid_force_xmax_lin` | `0.2` | 力控各平移轴行程 [m]；实测越界切 HOLD |
| `compliance_hybrid_force_xmax_ang` | `0.3` | 力控各旋转轴行程 [rad]；实测越界切 HOLD |
| `compliance_hybrid_force_xmax_margin_ratio` | `0.2` | 软限渐缓区占 xmax 比例 |

### 第三方位置环：延迟、带宽与指令领先量

底层接收位置指令时，`v_des=0` 只会停止累加目标，并不能撤销已经发出的目标。
接触瞬间，实测位置仍落后于指令位置，位置环会继续追踪这段差值，使接触力继续增大。
积分充能和力／速度滤波会放大过冲；即使力积分为零，位置环延迟仍会产生接触峰值。
低速线性接触的额外力可粗估为 `k_env·v_approach·T_response`，但第三方伺服的谐振、
插值、饱和和反馈延迟都会改变实际结果。

`compliance_servo_guard_enable=true` 时，控制器按以下链路限制这种积压：

1. 根据位置环带宽、延迟及外层滤波时间常数计算外环速率上限，限制位置 P 增益和力导纳增益。
2. 自由段按刚度上界和力增长预算限制接近速度；接触后仍使用有界导纳调节力。
3. 逆解、关节限幅和腰部求解完成后，用实测／指令两份完整 FK 检查选中力轴的领先量。
   超限时统一缩放本周期关节增量，覆盖双臂及腰部，并复查非线性 FK。
4. 实测 TCP 增量经过位置环响应时间尺度的低通，作为积分是否实现的依据；受限时冻结／泄漏积分。
   力控总指令行程按最终 FK 增量更新，包含 QP 残差、关节限幅和腰部贡献。

领先量定义为 base 系下的 `TCP_command − TCP_measured`；旋转取两姿态的最短轴角向量。
它约束选中的力轴，达到边界会同时降低同一关节路径上的切向运动速度，因此接触时路径进度可能变慢。
已有超限偏差不会被瞬间清零：允许向内收回，阻止继续扩大。静态承载所需的位置差可保留，
正常力控不会把整组关节指令持续拉回实测值。

已建立有效力反馈后，若力控仍启用而该臂 FT 掉线／超时，控制器在下一次求解前走实测位置 HOLD：
将有效实测关节位置写为保持目标，清除动态状态并锁定，需手动重新进入 COMPLIANCE。
这会替换尚未执行完的位置目标，避免只令外层速度归零后仍继续追踪旧目标。
初次等待 FT 或尚未完成校准不触发该掉线锁定；此时对应力轴积分和滤波速度清零，
最终守卫阻止这些方向新增指令位移。驱动器内部队列的替换语义及机械制动响应由厂商实现决定，
HOLD 不等同于硬件急停，也不能保证实际机械臂瞬时停止。

| 参数 | 代码默认值 | 说明 |
|------|------------|------|
| `compliance_servo_guard_enable` | `true` | 启用延迟／带宽约束和最终指令领先量守卫 |
| `compliance_servo_delay` | `0.04` | 位置指令传输／执行延迟估计 [s]，应计入可见的反馈延迟 |
| `compliance_servo_bandwidth_hz` | `3.0` | 最弱工作方向的位置环可用带宽估计 [Hz] |
| `compliance_servo_bandwidth_ratio` | `0.2` | 外环／位置环带宽比例上限，取值 `(0, 0.25]` |
| `compliance_servo_stiffness_bound` | `[50000,50000,50000,100,100,100]` | 各力轴的接触刚度上界 [N/m, Nm/rad]；不是自动辨识结果 |
| `compliance_servo_max_lead` | `[0.0003,0.0003,0.0003,0.015,0.015,0.015]` | 各力轴的指令领先量上限 [m, rad]，独立于总行程上限；按 ≈1.25×`force_vmax`×`response_horizon` 取 |
| `compliance_hybrid_force_vmax` | `[0.002,0.002,0.002,0.05,0.05,0.05]` | 力轴独立速度上限 [m/s, rad/s]；仍受原笛卡尔／关节速度约束 |

> 早期版本还有一个 `compliance_servo_force_rise_budget`（按环境刚度反解接近速度），已删除。
> 原因：盲接近的首接触峰值恒为 `k_env · v · T_act`，与所用控制律无关——执行器在这段时间
> 内停不下来。给定刚度上界并不能让接近同时做到“快”和“软”，它只是把速度压成
> `budget/(k_bound·T_resp)`，而且必须事先知道工件刚度。现在改为：接近速度由用户给定，
> 峰值按 `F_des + k_env · v · T_act` 估算并对上表说明的硬接触取值负责。

延迟、带宽及六维数组必须有限且为正；数组须恰好六项。代码初值用于没有辨识数据时保守起步，
不表示已测得当前机器人延迟为 40 ms、带宽为 3 Hz。旧配置中的 34 ms／3 Hz 注释也不能替代
当前机型、负载和姿态下的辨识。减小带宽估计、提高延迟或刚度上界通常会降低响应速度。

设 `tau_filter = -0.002/log(1-alpha_500Hz)`，两层滤波分别计入：

```text
outer_rate = min(2*pi*servo_bandwidth_hz*bandwidth_ratio,
                 0.5/(servo_delay + tau_wrench + tau_velocity))
D_effective = max(D_configured, stiffness_bound/outer_rate)
position_gain = min(K/(1+D_position), outer_rate)
response_horizon = servo_delay + 1/(2*pi*servo_bandwidth_hz)
                   + tau_wrench + tau_velocity
approach_limit = min(force_vmax,
                     max_lead/response_horizon)
```

这些是保守的外环整定规则和指令约束，不是任意未知驱动器及任意刚性接触下的稳定性证明。
实际刚度超过配置上界、负载变化导致伺服谐振，或厂商队列仍保留旧位置目标时，仍可能过冲。
领先量过小也可能限制达到目标力；应核对静态承载偏差，不能仅为加快速度而放大该值。

有日志后可按以下顺序标定，离线分析本身不发送机械臂运动指令：

1. 使用同一时钟下的真实位置 command interface 和 state interface 记录。目标话题不等于最终位置指令。
2. 用工作区 `scripts/analyze_position_loop.py` 分析 CSV 或 rosbag，查看拟合频段、相干性、
   阶跃超调和谐振峰。它估计的是等效延迟，不能单凭低频相位斜率分离纯传输延迟与伺服滞后。
3. 按最弱方向／负载选择带宽和延迟，保留外环带宽余量；根据接触力与实测压入量估计刚度上界。
4. 先核对接触门控、力增长预算和低速接近，再查看 `servo guard` 日志中的领先量及路径缩放。
   若持续受限，区分驱动器跟踪慢、静态承载偏差、关节限位及环境刚度，随后调整对应参数。
5. 将实测值写入机型 `compliance.yaml`，保留接触、退让、目标力反向、FT 丢失和负载变化的验证记录。

本次代码及离线验证不会自动更新运行中机械臂的参数或发送运动指令；部署后的实际接触性能需在机验证。

### 曲面贴合：目标姿态偏置

贴合由两层叠加而成，**都不进关节位置积分，只偏置目标姿态，由位控轴跟踪**：

| 层 | 输入 | 开关 | 用途 |
|----|------|------|------|
| ① 标称偏转 | 你给的角度 `compliance_align_cmd_rpy`（TCP 系 RPY [rad]） | 恒生效（为 0 时无影响） | 工件倾角已知时**直接命令**工具倾多少 |
| ② 力矩外环 | 实测力矩误差 → 导纳 → 轴角偏置 θ_bias（有界） | `compliance_align_enable`（默认 `false`） | 只修 ① 之后的残余贴合误差 |

```
目标姿态 R_tgt  ←① R_tgt·R(cmd)         （TCP 系，绕目标位置旋转）
                ←② R(θ_bias)·上一步      （base 系，力矩误差驱动，|θ_bias|≤align_max）
                → 位控轴(S=0) 用 K·Δx 跟踪
```

两层都只改姿态：目标位置（通常是接触点/TCP）保持不变，所以工具是**绕接触点倾转**，不会产生切向平移。

标称偏转有两个入口，**按需选一个**：

| 入口 | 速率 | 适用 |
|------|------|------|
| 参数 `compliance_align_cmd_rpy` | 变更时生效（`updateParam()` 有 1 s 兜底刷新） | 固定倾角、手调 |
| 话题 `/left_align_cmd`、`/right_align_cmd`（`std_msgs/Float64MultiArray[3]` = TCP 系 RPY [rad]） | **逐周期**（500 Hz 环路每拍读最新值） | 倾角随路径连续变化（曲面扫掠、锥面、变曲率） |

```bash
# 静态：绕工具 y 轴倾 5°
ros2 param set /ocs2_arm_controller compliance_align_cmd_rpy "[0.0, 0.0873, 0.0]"

# 逐周期流式（100~500 Hz 都可以，控制器每拍取最新一条）
ros2 topic pub -r 100 /left_align_cmd std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0873, 0.0]}"
```

话题一旦收到过合法消息（3 个有限值）就**覆盖**参数值，直到重新进入 COMPLIANCE（`enter()` 会清掉，回落到参数默认）。没有超时失效：流停了就保持最后的倾角。

它和 `align_enabled` 无关：只想要固定/流式倾角时不打开力矩环；想让力矩环再自动修残余时打开 `compliance_align_enable`，两者叠加（力矩偏置在外面，base 系）。

为什么这样才鲁棒：

- **位控轴永远有增益**（$K\Delta x$）。环境给增益（弹性接触）→ 力矩误差被闭合，贴合成功；
- 环境不给增益（刚性/无 $k_\theta$）→ 偏置只是**有界地错**（`align_max`，默认 15°），**不会 windup、不会越顶越狠**；
- 力矩消失或失去接触后由 `align_release` 自动回中（弹簧卸力后自然回位）；
- **不加回弹项**：偏置本身就是"该姿态需要的让位量"，加弹簧会跟积分抢权限（可纠正量会被压到 $k_{i,max}/(D\cdot K)$ 量级）；有界 + 无接触回中已经够稳；
- **转动中心是目标位置（TCP/接触点）**：只改姿态、不动位置目标，所以接触点不迁移。`compliance_align_rcc` 目前只保留配置位与遥测，不产生平移补偿（旧的 $\Delta_\perp=(f\times\tau)/|f|^2$ 已移除）；
- 以唯一选中的平移力控轴作为贴合法向，与法兰朝向、实测合力方向无关。选择 Z 时沿 Z 力控，贴合只绕 X/Y 修正，不产生绕 Z 的偏置；切换轴时清除新法向上的历史偏置和积分。
- 未选或选择多个平移力控轴时无法确定唯一贴合法向，清除贴合偏置和积分；平移力控仍照常执行。
- 所选法向上的实测力绝对值小于 `kAlignMinForce`（1 N）或未完成校准时不做对准，偏置按回弹速率回中。

**要求：`rx/ry/rz` 用 `S=0`。** 外环负责偏置，位控负责跟踪；若这三轴仍是 `S=1`，外环偏置的目标位姿没有任何位控轴去跟，会打节流 WARN 提醒。曲面追踪时，路径/遥操作照常给 `target`，外环只叠加姿态偏置。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_align_cmd_rpy` | `[0, 0, 0]` | 标称偏转（TCP 系 RPY [rad]），开环叠加，力矩环只修残余 |
| `compliance_align_enable` | `false` | 启用贴合外环（力矩轴需 `S=0`） |
| `compliance_align_max` | `0.26` | 姿态偏置上限 [rad]（15°）——决定最大可纠正的倾角 |
| `compliance_align_release` | `1.0` | 无接触时偏置的回中速率 [1/s]（弹簧卸力后自动回位） |
| `compliance_align_rcc` | `true` | 仅保留配置位与遥测，当前不做平移补偿 |

**操作**：在 **ComplianceForcePanel → 曲面贴合** 分组里勾选「启用贴合外环」，设好最大偏置角、
回中速率与 RCC，然后点 **应用设定**（与力控轴、F_des 一并下发）。面板同时显示左右臂当前让位角
并提示旋转轴是否已改为位控。也可以直接 `ros2 param set`：

```bash
ros2 param set /ocs2_arm_controller compliance_align_enable true
ros2 param set /ocs2_arm_controller compliance_align_max 0.26      # 15°
ros2 param set /ocs2_arm_controller compliance_align_release 1.0
ros2 param set /ocs2_arm_controller compliance_align_rcc true
```

遥测：`/compliance_force_status` 的 `align_enabled` / `align_max` / `align_release` /
`align_rcc` / `align_bias_left[3]` / `align_bias_right[3]`（base 系轴角向量，模长即让位角）。

### 曲面追踪配置服务

控制器配置后提供 `/set_surface_tracking`（命名空间下使用相对名称），类型为
`arms_ros2_control_msgs/srv/SetSurfaceTracking`。请求字段 `enable` 开启或关闭贴合外环，
`max_bias_angle` 设置最大姿态偏置角，单位为弧度，必须有限且非负。
两项参数原子更新；非法请求不修改配置，响应通过 `success` 和 `message` 返回结果。

```bash
# 开启，最大偏置约 15 度
ros2 service call /set_surface_tracking arms_ros2_control_msgs/srv/SetSurfaceTracking \
  "{enable: true, max_bias_angle: 0.26}"
# 关闭，并保留 0.26 rad 上限
ros2 service call /set_surface_tracking arms_ros2_control_msgs/srv/SetSurfaceTracking \
  "{enable: false, max_bias_angle: 0.26}"
```

此服务只设置 `compliance_align_enable` 和 `compliance_align_max`，不切换 FSM、
不设置轴选择或目标力。实际追踪仍需处于 COMPLIANCE、FT 有效、校准完成且
Rx/Ry/Rz 为位控。返回成功表示配置已接受，控制循环下一次读取参数时生效。

### 贴合状态与坐标系

力控和曲面贴合使用 `compliance_teleop_base_frame`（默认取模型 `baseFrame`），
力矩参考点为受控 TCP。`compliance_gravity_frame` 只用于计算重力方向，
不作为力控坐标系。TF 不可用时仅允许使用模型中同名传感器框架的 FK；
两种方式都失败或结果非有限时转入 HOLD。

贴合外环使用独立的力矩积分。失去接触、FT 失效或尚未完成校准时，
该积分清零，姿态偏置按 `compliance_align_release` 平滑回中。
关闭／开启贴合、重新清零传感器及重新进入 COMPLIANCE 会重置贴合偏置和积分。
关闭贴合后恢复原始目标位姿，由现有位置控制限速／加速度处理跟踪过程。

### 鲁棒导纳：响应守卫

力控轴的信号链是 `wrench → err → 1/D 速度 → 逆解 → 关节位置指令`，**到这里就断了**——闭环必须由环境合上。力轴的环境能合上（压深必然增加反力），力矩轴常常合不上，那条通路就变成开环积分器：误差恒定、位置指令无界累积。

- **总指令行程有界**：伺服守卫启用时累计最终 FK 指令增量；关闭时沿用导纳速度积分。它限制会话内总行程；指令相对实测的瞬时领先量由独立伺服守卫限制。
- **响应守卫**：累积行程比 `实测/指令` ≈ 0（请求了但没动）持续 `stall_time` → **保持、不升级**，并让虚拟位移缓慢回退以自动重试。用累积行程比而非瞬时速度比，避免被底层位置环延迟误判。

### 关节限幅与求解

#### 实测工作空间越界保护

对 **S=1 的力控方向**，每周期由实测关节位置计算 TCP 位姿，在双臂混合控制求解前检查：

- 每个方向启用时，以该时刻的实测位姿作为参考；目标位姿更新不会移动这个参考。
- 平移逐轴比较参考点的偏移；旋转按 base 轴分别累加**实测姿态的逐周期增量**（小角度旋转向量），
  得到"自本轴启用以来绕该轴的行程"。
  - 不再使用 `R_actual · R_referenceᵀ` 的最短旋转向量投影：该投影在总转角接近 180° 时会失真
    甚至恒为 0（越界保护整个失效），且旋转不可交换，会把别的轴转出的姿态算进本轴行程
    （力矩轴的行程预算被别的轴吃掉 → 被软限位冻结后无法再调整）。
  - 行程是**有符号净转角**（转出去再转回来会归零），不是路径长度。
  - 力控轴顶到行程限位、输出被强制归零时：抛出节流 WARN，并在诊断日志 `fdisp` 里以 `!` 标记。
- 接近边界按原有渐缓区减速；任一臂的任一力控方向实测越界时，停止本周期混合控制输出，
  将双臂位置指令设为当前有效实测关节位置、速度前馈归零，并在 FSM 下一周期进入 HOLD。
- 日志输出手臂、方向、实测偏移及上限。触发后保持锁定，移动回范围内也不会自动恢复 COMPLIANCE；
  手动重新进入会建立新的参考。关闭力控轴的当周期仍检查其原边界，避免切换掩盖越界。
- 力控开启时，缺失／非有限位置反馈、运动学不可用或无效行程上限也会请求 HOLD。

这沿用力控行程参数，不对 S=0 的位控方向额外设置固定空间边界；上下限是逐轴值，不是平移距离球半径。
HOLD 保持触发位置，不自动规划回退，也不等同于硬件急停；持续外力仍可能推动机械臂。

#### 自碰撞：进逆解的速度约束

碰撞不是"撞上了再停"，而是在**求逆解时**就作为约束参与求解。宿主控制器把 OCS2 用的
同一套几何（`selfCollision.collisionLinkPairs`）注入 COMPLIANCE（`setCollisionModel()`），
本状态每 `compliance_collision_check_hz`（默认 50 Hz）在**指令构型**上求：

```
d_k(q)        第 k 对的最短距离 [m]
g_k = ∂d_k/∂q 距离梯度 [m/rad]（最近点 + 帧雅可比解析得到，Pinocchio 4 已无
              computeDistanceDerivatives；v_p = J_v·q̇ + ω × r）
ḋ_k = g_k·q̇
```

于是"不要撞上"就是一条速度线性约束，进入每个控制周期的逆解：

```
ḋ_k ≥ −ξ(d_k),   ξ(d) = clamp(approach_vel · (d − safe) / (activate − safe), −approach_vel, approach_vel)
```

- `d ≥ activate`：不加约束，正常跟踪。
- `safe ≤ d < activate`：允许的接近速度随距离线性收敛到 0，越近越慢。
- `d < safe`：要求主动退让（ḋ ≥ +approach_vel），把手臂推回安全间隙。
- 求解统一走 `solveWithCollisionConstraints()`（QP / DLS 共用一个入口，区别只是有没有速度盒）：
  先解不含碰撞约束的基线（有盒即盒约束 QP，无盒即 DLS）；两种方法**都**跑同一套碰撞检测，
  把违反的约束当**等式**，用 KKT
  （`H = JᵀJ + diag(λ²)`，`g = Jᵀv`）**重新求最优解**——任务在约束的子空间里重新分配，而不是
  简单减掉一维；KKT 解再夹盒，夹盒若把最近的约束顶出去，就丢更远的行重解，直到最近的满足
  或只剩它（**间隙越小越紧急**）。约束集本身不可行（两对碰撞要求相反方向）时也走这条路径。
- **DLS 路径**（`compliance_hybrid_inverse_method: DLS`）：DLS 本来没有速度盒，所以不做夹取，
  同一个 KKT 就是"带碰撞约束的阻尼最小二乘"——奇异方向仍由 λ 衰减，被约束挡住的运动量自动
  转移到零空间（典型表现：末端保持跟踪，肘/腕把手臂撑开）。关节速度盒仍由
  `finalizeArmSolve` 的事后 clamp / 限位逃逸处理（DLS 本来就如此）。
- 分体模式每条臂的 7 个变量；全身模式（`compliance_waist_mode: qp`）用
  `[腰, 左7, 右7]` 的联合变量，腰部也能参与让位。
- 每周期最多 4 条约束（同一时刻真正贴很近的对很少），按距离升序取。

**软激活（消除跨过 `activate` 时的 q̇ 阶跃）**：硬约束在 `d = activate` 处凭空多出
一整行，而且右端是 `−ξ(activate) = −approach ≠ 0`，于是 `q̇` 会从"任务速度"一步
跳到 `−approach`。这里在 `activate` 内侧留一条带宽 `compliance_collision_soft_band`
（默认 0.02 m），用**基线解的实际接近速度** `b_base = a·x_base` 做插值：

```
w      = clamp((activate − d) / band, 0, 1)
b_soft = (1 − w)·b_base + w·(−ξ(d))
```

- `d = activate`（`w = 0`）：约束恰好等于基线解 → **非绑定**，`q̇` 不跳；
- `d ≤ activate − band`（`w = 1`）：退化成原来的硬约束；
- 只在基线本就会违反时才生成行，基线已在退让时不加行。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_collision_soft_band` | `0.02` | 软激活带宽 [m]；`0` = 关闭，恢复硬切换 |

**距离/梯度的时域对齐（消除 20 ms 陈旧）**：距离与梯度按
`compliance_collision_check_hz`（默认 50 Hz）刷新，而逆解按控制频率（500 Hz）跑。
中间周期不能拿 20 ms 前的几何去约束当前构型，所以每个控制周期用**一阶预测**把
距离推进到当前指令构型：

```
d(q_now) ≈ d(q_eval) + g·(q_now − q_eval)
```

`g` 就是上面算出来的距离梯度，代价是每条约束一次点积（无额外 FCL）。它同时解决
两类现象：

- 手臂每周期都在动，旧距离会让约束"刚满足又立刻违反"——表现为贴边时的顿挫；
- 20 ms 内累积的位移不再被忽略，靠近时更早开始减速。

预测始终从**刷新时刻记录的原始距离**推进（不是逐周期累加），所以不会漂移；
停机守卫仍然使用实测距离（`collision_min_distance_`），避免预测误差导致误停机。

**兜底停机**：距离仍低于 `selfCollision.minimumDistance` 时保持实测位置并锁存到 HOLD
（日志 `COMPLIANCE self-collision protection`）。与工作空间越界一样不会自动恢复，
退出后可用 MOVEJ/手动把手臂移出再重新进入。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_collision_avoid_enable` | `true` | 关闭后不再把约束送进逆解（只剩兜底停机） |
| `compliance_collision_safe_distance` | `0.02` | 允许停住的最小间隙 [m]；必须 > `minimumDistance` |
| `compliance_collision_activate_distance` | `0.06` | 进入该距离开始约束 [m] |
| `compliance_collision_approach_vel` | `0.02` | 允许的最大接近/退让速度 [m/s] |
| `compliance_collision_check_hz` | `50.0` | 距离/梯度刷新频率（粗筛后每拍约 3 对，W2 实测 ~6 µs） |
| `compliance_collision_guard_enable` | `true` | 兜底停机开关（不影响上面的避让） |
| `compliance_collision_max_pairs` | `12.0` | 单次最多真正跑 FCL 的对数（按包围球下界取最近的）。YAML 写 `12.0`：它是 double 参数，写整数会被 rclcpp 拒绝 |
| `compliance_collision_budget_us` | `500` | 单次评估的 FCL 时间预算 [µs]；0 = 不限 |


#### 开销（实测）

`bench_collision_solve`（`arms_controller_common/bench/`）用真实模型 + 真实碰撞对测量：

```bash
colcon build --packages-select arms_controller_common \
  --cmake-args -DARMS_CONTROLLER_COMMON_BUILD_BENCH=ON
# 参数：<urdf> <task.info> [样本数] [random|near_contact|near_home] [max_pairs] [budget_us]
ros2 run arms_controller_common bench_collision_solve \
  /path/to/robot.urdf /path/to/config/ocs2/fixed_base.info 5000 near_contact
```

W2 全身（42 对连杆 → 58 个碰撞对，圆柱 + 少量手部网格），20000 个**近接触**构型
（只保留最小间隙落在 `[safe, activate]` 的，每个都触发活动集），任务故意顶着最近那对
碰撞推进：

| 阶段 | mean | p50 | p95 | p99 | 占 2 ms |
|------|------|-----|-----|-----|---------|
| 碰撞检测（FK+FCL+梯度） | 6.3 µs | 6.1 | 8.0 | 8.4 | 0.32% |
| 单臂 QP（7 变量，仅盒） | 0.5 µs | 0.5 | 0.5 | 0.5 | 0.02% |
| 单臂 QP + 碰撞约束 | 0.8 µs | 0.7 | 1.2 | 1.2 | 0.04% |
| 单臂 DLS + 碰撞约束 | 0.6 µs | 0.4 | 0.9 | 1.0 | 0.03% |
| 腰+双臂 QP（15 变量，仅盒） | 1.3 µs | 1.3 | 1.4 | 1.4 | 0.07% |
| 腰+双臂 QP + 碰撞约束 | 2.6 µs | 2.6 | 2.7 | 2.8 | 0.13% |
| 腰+双臂 DLS + 碰撞约束 | 2.1 µs | 2.1 | 2.2 | 2.3 | 0.11% |

**粗筛把 58 对压到每拍 3.3 对**（包围球下界已超 `activate` 的直接跳过），
检测按 50 Hz 刷新 → 摊薄 **0.6 µs + 求解 1.5 µs ≈ 2 µs/周期（0.1% 预算）**。

#### 穿透时的语义（为什么必须保留带符号距离）

`enable_signed_distance` 必须保持 coal 默认的 `true`：

| 配置 | 分离时 | 穿透时 |
|------|--------|--------|
| `true`（默认，本项目采用） | 距离/法向正常，0.3–0.4 µs | 距离为**负**（真实穿透深度）+ 有效法向；EPA 5–10 µs（圆柱） |
| `false` | 同左 | `min_distance ≡ +0`，`nearest_points`/`normal` **全是 NaN** |

关掉它以后，距离虽然还是 0（足够让停机守卫触发），但**方向没了**：约束建不出梯度，
"按最大退让处理"根本无从谈起，只能整场转 HOLD。而代价只在穿透那一拍出现，
所以没有理由关。

另一个坑：**穿透时不能用 `(p2−p1)` 归一化当方向**。coal 的 `normal` 定义是
`(p2−p1)/d`，`d<0` 时两者符号相反（实测 −10 cm 穿透时 `(p2−p1)` 指向 −z，真实梯度是
+z）。代码直接用 `DistanceResult::normal`（判定用有限差分核对过，分离/穿透两种情形
都一致），只在它退化时才退回两几何体中心连线。

#### 开销由碰撞体类型决定，不是约束数

同一个 M6 模型（28 对连杆）换碰撞体，检测耗时差 3 个数量级：

| 碰撞体 | 单次检测 | 说明 |
|--------|----------|------|
| `collider:=simple`（圆柱/盒） | **5 µs** | 每拍约 1 对 FCL |
| `collider:=convex`（默认，BVH 网格） | **3.2 ms**（预算截断后仍超） | 单对网格-网格 ~70 ms |

网格慢的原因已定位，**不是** EPA，也**不是** BVH 没建树（`getNumBVs = 2×tris`，
AABB 也有限）：coal 对网格-网格距离走支撑函数，51k 三角形的网格单次调用约 70 ms，
**即使两个几何体相距 1.6 m**。下列办法都无效（实测）：`rel_err` / `abs_err`、
`gjk_max_iterations=100`、`enable_cached_gjk_guess=false`、`computeLocalAABB()`、
`buildTree()`。

因此：

- 500 Hz 环路里**必须用基本体**碰撞模型（圆柱/盒/球）；网格只留给可视化或 MPC 端。
- 必须用网格时，靠 `compliance_collision_max_pairs` + `compliance_collision_budget_us`
  兜住单周期上限（按包围球下界近→远取对，超预算立刻停；漏掉的都是更远的对，
  下一拍再算）。注意预算只能限制"跑几对"，单对网格本身就超预算时仍会超时，
  所以这只是兜底，不是解决方案。

#### 两种模式

| 模式 | 控制器 | 求解 | 腰部 |
|------|--------|------|------|
| 分体 | `ocs2_arm_controller`（`joints` 只有两臂） | 每臂独立，`compliance_hybrid_inverse_method`（w2 配 **QP**，盒进求解；DLS 仅作对照） | 无腰关节，`waist_index=-1`，不参与 |
| 全身 | `ocs2_wbc_controller`（`joints` 含 `body_joint1~4`） | `compliance_waist_mode: qp` → **联合 QP**（腰部 + 双臂一次求解） | 作为变量参与，与双臂竞争 |

分体模式判定在 `jointWaistSolveActive()`：`waist_enabled_ && waist_index_ >= 0 &&
waist_mode_ == "qp"`。没有腰关节时恒为 false，因此分体模式始终走每臂 DLS/QP，
求解器选择保持独立；最终位置指令仍经过共同的伺服守卫。

#### 全身模式的联合求解（`compliance_waist_mode: qp`）

`ocs2_wbc_controller` 的关节包含腰部时，COMPLIANCE 可以把**腰部与双臂放进同一个 QP**：

```
变量  x = [ q̇_waist , q̇_left(7) , q̇_right(7) ]

min   Σ_arm ‖ W (J_arm · x − v_des) ‖²  +  λ²‖q̇_arm‖² + (λ·w_waist)²·q̇_waist²
s.t.  |q̇_arm,i| ≤ vmax_i                (关节限位/6-7 轴耦合边界的软减速盒)
      |q̇_waist| ≤ compliance_waist_rate
      q_waist + q̇_waist·dt ∈ ±compliance_waist_soft_limit
```

- 腰部的雅可比列由 `ArmKinematics::computeAuxJacobian()` 取（`LOCAL_WORLD_ALIGNED`、
  两臂各自的末端帧），它同时出现在两臂的任务行里——所以必须一次求解；按臂分开解
  会得到两个互相矛盾的腰速度。
- 分配比例由 `compliance_qp_waist_weight` 控制：<1 更愿意用腰，>1 更保守。注意腰的
  力臂 r（末端到腰轴的水平距离）会把 `q̇_waist` 放大成末端速度 `r·ω`，权重不要按
  关节速度的量级去拍。
- 输出仍然是**位置指令**（`hold_positions_` 积分），软限位直接作为速度盒约束，
  最终下发量还需经过关节数值保护和双臂／腰部共用的伺服领先量守卫；守卫按共同路径比例缩放。
- **逐轴限位进盒**：两臂 14 个关节沿用 `vmax_up/dn`（URDF 限位 + `compliance_hybrid_joint_limit_margin`
  + 6/7 轴 L1 耦合的软减速）；腰部的位置盒取 `URDF 限位 ∩ compliance_waist_soft_limit`，
  速度盒取 `min(compliance_waist_rate, URDF velocityLimit)`。配置的软限位只能收紧、
  不能放大 URDF 限位。
- 联合求解固定使用 QP：`compliance_hybrid_inverse_method` 只对单臂求解（非 `qp`
  模式）有效；腰部参与时会日志告警说明该项被忽略。
- `manual` / `follow_target` 两种旧策略保留：它们不走 QP，由独立的腰通道驱动。

#### 关节参数

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_hybrid_joint_vmax` | `0.8` | 关节速度上限 [rad/s] |
| `compliance_hybrid_joint_limit_margin` | `0.02` | 关节限位裕度 [rad] |
| `compliance_wrist_coupling_max` | `0.0`（关闭） | 6/7 轴耦合上限：\|q6\|+\|q7\| ≤ max [rad]（110° = `1.9199`，说明书图 4-4 八边形可行域的斜边；直边已由 URDF 限位覆盖）。≤0 关闭。w2/M6 CCS 配 `1.9199`；**只有 QP 把盒放进求解**，DLS 下仅由事后 L1 投影兜底 |
| `compliance_hybrid_dls_lambda` | `0.05` | DLS 正则化系数（DLS 不带速度盒，仅作对照/调试） |
| `compliance_hybrid_qp_lambda` | `1.0` | QP 正则化系数。任务增益 = σ²/(σ²+λ²)：λ=1.0 时 σ=0.5 只剩 20%，调跟踪增益先看这一项（w2 配 `0.1`） |
| `compliance_collision_avoid_enable` | `true` | 自碰撞速度约束进逆解（详见“自碰撞：进逆解的速度约束”）；false 只剩兜底停机 |
| `compliance_collision_guard_enable` | `true` | 低于 `minimumDistance` 时的兜底停机 |

### 力信号与校准

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_wrench_lpf_alpha` | `0.15` | EMA 滤波 |
| `compliance_zero_cal_duration` | `10.0` | 零力校准时长 [s] |
| `compliance_zero_cal_settle` | `0.2` | 校准前等待 [s] |
| `compliance_zero_cal_still_vel` | `0.02` | 静止阈值 [rad/s] |
| `compliance_gravity_accel` | `9.81` | 重力加速度 |
| `compliance_ft_timeout_sec` | `0.2` | FT 超时 [s] |
| `left_dyn_param` / `right_dyn_param` | `[]` | 工具动力学 `[mass_kg, com_x/y/z_mm]` |

### 遥操作

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_teleop_enable` | `true` | 允许 target topic |
| `compliance_teleop_base_frame` | `.info` 的 `model_information.baseFrame`（随机型/模式：base_footprint / arm_base / …） | 力/位姿参考系（勿在 yaml 硬编码覆盖） |
| `compliance_gravity_frame` | `world` | 重力补偿参考系 |

---

## 常用场景

**纯位姿跟踪**（默认）：S 矩阵保持默认，拖拽 marker；力控轴维持 F_des=0。

**全轴浮动（导纳）**：
```bash
ros2 param set /ocs2_arm_controller compliance_task_selection "[1,1,1,1,1,1]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint "[0.0,0.0,0.0,0.0,0.0,0.0]"
```

**接触力控（X 向 5 N，其余位控）**：
```bash
ros2 param set /ocs2_arm_controller compliance_task_selection "[1,0,0,0,0,0]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint "[5.0,0.0,0.0,0.0,0.0,0.0]"
```

**在线调参示例**：
```bash
ros2 param set /ocs2_arm_controller compliance_hybrid_pos_stiffness "[30,30,30,15,15,15]"
ros2 param set /ocs2_arm_controller compliance_hybrid_force_damping "[10000,10000,10000,500,500,500]"
ros2 param set /ocs2_arm_controller compliance_hybrid_force_xmax_lin 0.5
ros2 param set /ocs2_arm_controller compliance_zero_cal_duration 5.0
```

---

## 诊断

| 日志 / 状态 | 含义 |
|-------------|------|
| `zero_cal=done FT(L=on)` | 校准完成，力控可用 |
| `zero_cal=running` | 校准中，保持静止 |
| `zero_cal=waiting_FT` | 等待 FT（超时后跳过） |
| `ft_ok=0` | 初始等待 FT／未校准时力轴不新增位移；已建立反馈后掉线且仍启用力控则锁定到实测位置 HOLD，需手动重入 |

| 现象 | 处理 |
|------|------|
| Panel「等待 COMPLIANCE…」 | 切到 COMPLIANCE 状态 |
| 无 status 话题 | `ros2 topic list \| grep compliance` |
| F_meas 全 0 | 查 `robot.local.yaml` FT 配置与 `ros2 control list_controllers \| grep ft` |
| 力方向反 | `compliance_force_feedback_sign` 改为 `1.0` |
| 力控力矩轴不响应扭矩偏差、扭矩一直增大不回弹 | 看 `fdisp`：`?` = 响应守卫已确认"环境没有给增益"（保持中）；`!` = 行程用尽。两者都不解决物理问题——需加弹性层（造出 $k_\theta$）、把 TCP 标到接触面中心、或把该轴改回位控 `S=0` |
| 拖拽时低频振荡（1–3 Hz） | 先核对位置环带宽、延迟、刚度上界与指令领先量；必要时增大力阻尼或积分泄漏。减小速度滤波 alpha 会增加相位滞后，不能一律作为抗振措施 |
| 接触瞬间力过冲（设定 -5 N 冲到 -10 N 之类） | 首查位置指令领先量和底层响应延迟；外环速度归零后，底层仍可能追踪积压目标。启用伺服守卫与接触门控，核对刚度上界及力增长预算；积分、滤波和零偏作为另外的检查项 |

### 诊断日志（排查"追踪不到位/下垂"）

`compliance_diag_log`（默认 **false**，需要排查时显式设为 true）+ `compliance_diag_log_period`（默认 1.0 s）控制，
每个臂每周期节流输出一行：

```
[COMPLIANCE diag] left err=[-- -- -- +0.012 +0.004 -0.031] | v=[+0.02 +0.01 -0.03 +0.05 +0.02 +0.16] vach=[+0.02 +0.01 -0.03 +0.05 +0.02 +0.16] res=0.003 | |qdot|=0.0031 escape=0.000/0.00 smin=0.042 kkt=0.00e+00 align=[0.0e+00 0.0e+00 pos=0.0e+00] clip=0.0e+00 bounds=[] sat=[] jlim=[3@hi 5@lo] | qgap=[j1 +0.0000] tcp_gap=[0.001 m 0.002 rad] target=[0 0.000 m 0.000 rad] | f_err=[1.20 0.20 0.10 0.90 0.05 0.02] f_eff=[0.70 0.00 0.00 0.40 0.00 0.00] fdisp=[+0.0201 +0.0000 +0.0000 +0.3000! +0.0000 +0.0000]
```

| 字段 | 含义 | 指向的问题 |
|---|---|---|
| `err` | **位控轴**的位置/姿态误差（base 系，m/rad；力控轴显示 `--`） | 误差大且不收敛 = 没追上 |
| `v` | 逆解前的笛卡尔速度请求（任务限幅后，最终伺服守卫前） | 误差大但 v 小 → 上游（力轴死区／带宽约束）；v 大仍不追 → 逆解、伺服守卫或硬件跟踪 |
| `vach` | `J_arm·qdot_arm` 的指令任务速度；不是机器人实测速度，也未包含共享腰部贡献及之后的最终伺服缩放 | `v` 与 `vach` 差距大反映逆解衰减；两者接近不能证明第三方位置环已执行 |
| `res` | 位控轴**不可达残差**（v−vach 的范数） | 持续接近 \|v\| 且 \|qdot\|≈0 → 目标不可达，已停在最近可达点（λ 阻尼收敛点） |
| `\|qdot\|` | 关节速度范数 | v 大但 qdot≈0 → 奇异衰减 |
| `smin` | J 最小奇异值 | <0.05 且伴随上述现象 → 接近奇异构型 |
| `jlim` | 本周期被限位钳制的关节（`idx@hi/lo`；`coupling` = 6/7 轴 L1 耦合投影生效） | 非空 → 目标超出可达空间，关节顶限位 |
| `f_err`/`f_eff` | 力轴误差 / 死区后误差（N、N·m） | 静止无接触时 \|f_err\|>deadband → 零力残差（重新校零或加大死区） |
| `fdisp` | 力控轴行程 **指令/实测**（m / rad）。指令侧涨而实测侧不涨 = 发了但没动；`!` = 指令行程顶到软限位；`?` = 已确认停滞（保持、不升级） | 出现 `?` 或 `!` 且 `f_err` 持续大 = 该轴已无调整能力（环境不给增益 / 几何增益变号 / 行程用尽） |
| `align` | 贴合外环的姿态偏置轴角向量 [rad]（模长 = 当前让位角） | 持续增长到 `\|align\|=align_max` = 环境一直在推、贴合不到位；恒为 0 = 没有力矩误差或未启用 |
| `tcp_gap` | 实测末端 vs 当前缓存指令末端的平移／旋转距离（m/rad）；该诊断输出早于最终伺服守卫 | 增大可能来自位置环延迟、承载偏差或硬件跟踪误差；结合最终 `servo guard` 领先量日志判断 |


---

## 编译

```bash
colcon build --packages-select arms_ros2_control_msgs arms_rviz_control_plugin ocs2_arm_controller --symlink-install
source install/setup.bash
```
