# arms_ros2_control_msgs

ROS 2 接口包：[`arms_ros2_control`](../..) 系统所使用的 **msg / srv / action** 定义。接口契约与运行机制统一说明于本文件；`.msg` / `.srv` / `.action` 定义文件内仅保留结构定义与最简分组标签。

## 章节说明

| 章节 | 说明 | 包含接口 |
|------|------|----------|
| [1. 遥操（Teleop）](#1-遥操teleop) | 手柄/键盘与事件总线（VR/脚踏/外骨骼）的输入指令及模式状态锁存机制 | `Inputs`, `TeleopMode`, `TeleopModeState` |
| [2. 全身控制状态与计时（WBC）](#2-全身控制状态与计时wbc) | 全身/分体控制器的约束能力声明、模式状态反馈及 MPC 求解耗时 | `WbcCapability`, `WbcCurrentState`, `MpcTiming` |
| [3. 笛卡尔轨迹（直线运动 / 圆弧 / 多路点平滑）](#3-笛卡尔轨迹直线运动--圆弧--多路点平滑) | 末端直线、圆弧、多路点平滑轨迹的规划参数、坐标系及执行反馈接口 | `LinearMessage`, `CircleMessage`, `CartesianWaypoint`, `ExecuteLinear`, `ExecuteCircle`, `MovecUseIK`, `CartesianTrajectory` |
| [4. 关节空间轨迹](#4-关节空间轨迹) | 关节多路点定义及 MoveJ 轨迹动作的时长分配、转接比例与调度规则 | `JointWaypoint`, `JointTrajectory` |
| [5. 运动学求解](#5-运动学求解) | 正/逆运动学（FK / IK）求解器选择、输入输出约定与默认参数 | `KinematicsService` |
| [6. 腰部姿态](#6-腰部姿态) | 腰部升降/位姿动作目标及状态错误码 | `WaistLiftingPose` |

---

## 1. 遥操（Teleop）

系统提供两套并行的遥操接口契约：

| 路径 | 修改（command） | 反馈（status） | 反馈发布方 |
|------|-----------------|----------------|------------|
| 手柄 / 键盘 | `control_input`（`Inputs`）等 | `teleop_mode`（`TeleopMode`） | `joystick_teleop` / `keyboard_teleop` |
| 事件总线（VR / 脚踏 / 外骨骼） | `teleop/controller_state`（`Int32` 事件码） | `teleop/mode_state`（`TeleopModeState`） | `VrSession`（ATM） |

**职责与命名空间**：
- 模式变更统一经「修改链路」触发；灵巧手、UI 等下游统一订阅「反馈链路」获取当前模式状态。
- ATM 及遥操侧的修改、反馈、光学 R0、镜像锁存等话题均为**相对话题**，跟随所在节点的 ROS 命名空间（例如 `/robot_a/teleop/...`），支持多机独立部署与隔离。

### `Inputs`（msg）

高频增量控制消息（如话题 `control_input`）。

| 字段 | 类型 | 说明 |
|------|------|------|
| `x`, `y`, `z` | `float32` | 位置增量 |
| `roll`, `pitch`, `yaw` | `float32` | 姿态增量 |
| `target` | `int32` | 目标臂：`1` 为左臂，`2` 为右臂 |
| `hand_command` | `float32` | 夹爪指令：`NaN` 表示保持当前；`0` 闭合 / `1` 张开（`target_command`）；其余 `0~1` 浮点值表示开合比例（`target_percent`） |

### `TeleopMode`（msg）

手柄 / 键盘遥操模式快照（话题 `teleop_mode`）。建议 QoS 为 `Reliable` + `TransientLocal`：节点启动时发布初值，并在激活态、控制模式、镜像开关或速度档位变化时同步刷新。

| 字段 | 类型 | 说明 |
|------|------|------|
| `stamp` | `builtin_interfaces/Time` | 发布时间戳（`sec` + `nanosec`） |
| `active` | `bool` | 遥操使能状态：joystick 需右摇杆按下激活后置 `true`；keyboard 始终为 `true` |
| `control_mode` | `uint8` | `CONTROL_ARM=0`（控制末端）/ `CONTROL_CHASSIS=1`（控制底盘） |
| `mirror_movement` | `bool` | 镜像开关 |
| `speed_level` | `int32` | 速度档位：keyboard 为 `1~10`；joystick 为 `0`（LOW）/ `1`（HIGH） |
| `speed_scale` | `float32` | 实际速度倍率 |

**消费约定**：UI 通过 `TeleopMode` 展示手柄/键盘工作模式，并结合 `Inputs.target` 获取当前目标臂。由于 joystick 在底盘模式下会暂停周期发送 `Inputs`，UI 端需缓存最近一次接收到的 `target`。

### `TeleopModeState`（msg）

事件总线遥操模式锁存（话题 `teleop/mode_state`，由 ATM 的 `VrSession` / `ModeReporter` 发布）。VR 面键、脚踏板、外骨骼等外设向同命名空间下的 `teleop/controller_state` 发送事件码；模式状态变更后，由本消息统一广播当前的遥操状态。建议 QoS 为 `Reliable` + `TransientLocal`，启动发布一次并在字段变化时更新。

| 字段 | 类型 | 说明 |
|------|------|------|
| `stamp` | `builtin_interfaces/Time` | 发布时间戳 |
| `enabled` | `bool` | 事件总线遥操使能状态 |
| `update_mode` | `bool` | 跟踪状态：`true` 为更新（TELEOP ON，实时跟随）；`false` 为锁存（STORAGE） |
| `chassis_mode` | `bool` | 控制对象：`true` 为底盘遥控（事件 20）；`false` 为末端摇杆 |
| `yb_pause_semantics` | `bool` | `FULL_BODY` 拓扑下 Y/B 键语义：`false` 对应 WBC 单臂禁用/启用；`true` 对应遥操暂停/恢复 |
| `left_arm_paused` / `right_arm_paused` | `bool` | 左右臂遥操暂停标志（独立于 WBC `arm_state`） |
| `left_stick_plane` / `right_stick_plane` | `uint8` | 左右臂摇杆映射平面：`PLANE_XY=0` / `PLANE_Z_YAW=1` |
| `body_stick_plane` | `uint8` | 腰部左摇杆平面：`0` 为 XY；`1` 为 X_ROLL（前后 + 横滚） |
| `body_right_stick_plane` | `uint8` | 腰部右摇杆平面（预留）：`0` 为 Z_YAW（升降 + 偏航）；`1` 为 PITCH_YAW |
| `left_gripper_percent_mode` / `right_gripper_percent_mode` | `bool` | 夹爪控制模式：`true` 为比例模式；`false` 为开关模式 |
| `mirror_movement` | `bool` | 镜像开关 |
| `mirror_profile` | `uint8` | 镜像映射方案：`MIRROR_PROFILE_A=0` / `MIRROR_PROFILE_B=1`（当 `mirror_movement=true` 时生效） |
| `topology` | `uint8` | 控制拓扑（由 ATM 依据当前活跃控制器判定）：`TOPOLOGY_UNKNOWN=0` / `TOPOLOGY_SPLIT_BODY=1` / `TOPOLOGY_FULL_BODY=2` |

**消费约定**：灵巧手、DualHand 与 UI 均订阅同命名空间下的 `teleop/mode_state`，按需读取 `mirror_movement`、暂停标志、夹爪模式、`update_mode` 与 `topology`。夹爪的具体控制仍由 `*/target_command` / `*/target_percent` 话题承载，全身约束状态由 `WbcCurrentState` 提供。

---

## 2. 全身控制状态与计时（WBC）

描述 `ocs2_wbc_controller` 的能力声明、当前约束模式及求解耗时。分体控制器 `ocs2_arm_controller` 同样在 `~/wbc_capabilities` 与 `~/current_state` 上复用 `WbcCapability` / `WbcCurrentState`，用于上报 `has_home_joint_reference`、`has_bimanual_coupling`、`bimanual_state` 与 `home_joint_reference_enabled`。

### `WbcCapability`（msg）

控制器配置并具备的约束能力集合。

| 字段 | 类型 | 说明 |
|------|------|------|
| `has_mobile_base` | `bool` | 移动底盘规划可用 |
| `has_body_relative_constraint` | `bool` | 身体相对约束可用 |
| `has_waist_lock` | `bool` | 腰部关节锁定可用 |
| `has_head_coupling` | `bool` | 头腰耦合可用 |
| `has_custom_joint_lock` | `bool` | 自定义关节锁定可用 |
| `has_bimanual_coupling` | `bool` | 双臂耦合可用 |
| `body_tracking_ee_enabled` | `bool` | 身体 6D 末端跟踪已启用 |
| `head_tracking_ee_enabled` | `bool` | 头部 6D 跟踪已启用 |
| `head_midpoint_gaze_enabled` | `bool` | 双手末端中点注视已配置 |
| `has_home_joint_reference` | `bool` | HOME 关节参考软约束可用 |
| `base_tracking_enabled` | `bool` | 底盘平面跟随可用（具备移动底盘且外部 `world->base` TF 就绪） |
| `has_holonomic_base` | `bool` | 底盘支持横向移动（全向底盘，可输出 `linear.y`）；差速或固定底盘为 `false` |

### `WbcCurrentState`（msg）

控制器当前的实时约束模式。

| 字段 | 类型 | 取值与语义 |
|------|------|------------|
| `base_state` | `uint8` | `BASE_LOCKED=0`（底盘速度输入约束为 0）/ `BASE_UNLOCKED=1`（MPC 自由变量，无显式位姿目标）/ `BASE_TRACKING=2`（跟踪平面 `base_target` 的 `x, y, yaw`） |
| `body_state` | `uint8` | `BODY_FREE=0` / `BODY_VERTICAL=1` / `BODY_TRACKING=2` / `BODY_LOCKED=3` / `BODY_CUSTOM_LOCKED=5` |
| `bimanual_state` | `uint8` | `BIMANUAL_INDEPENDENT=0` / `BIMANUAL_COUPLED=1` |
| `left_arm_state` / `right_arm_state` | `uint8` | `ARM_DISABLED=0` / `ARM_ENABLED=1` |
| `home_joint_reference_enabled` | `bool` | HOME 关节参考约束开关状态 |
| `head_state` | `uint8` | 独立头部任务：`HEAD_DISABLED=0`（禁用）/ `HEAD_TRACKING=1`（6D 追踪）/ `HEAD_GAZE=2`（注视双手末端中点）/ `HEAD_FORWARD=3`（头腰联动朝前及腰部约束） |
| `head_midpoint_gaze_active` | `bool` | 中点注视任务激活态标志 |

**模式交互与编码机制**：
- `body_state` 始终上报用户选定的身体模式。进入 `HEAD_FORWARD`（朝前）时，头腰联动约束会临时接管身体约束，退出后恢复原身体模式；期间 RViz 面板保持身体下拉框禁用并隐藏身体 marker。
- `head_midpoint_gaze_active` 仅反映 `HEAD_GAZE` 约束任务的激活状态，与 `body_state` 相互独立，在切换至其它头部模式或执行 `HEAD_DISABLE` 时清除。
- 为容纳四态头部模式与底盘跟随位，OCS2 的 `ModeSchedule.mode_sequence` 与 `MpcObservation.mode` 采用 `uint16` 编码。

### `MpcTiming`（msg）

最近一次 MPC 求解耗时与配置的请求周期（单位：微秒 `μs`）。

| 字段 | 类型 | 说明 |
|------|------|------|
| `solve_us` | `int64` | 最近一次 MPC 求解耗时（微秒） |
| `period_us` | `int64` | 配置的 MPC 周期（微秒） |

---

## 3. 笛卡尔轨迹（直线运动 / 圆弧 / 多路点平滑）

末端空间规划与执行：参数消息描述运动目标与约束，服务接口提供同步调用，动作（Action）接口提供实时进度反馈。

### 参数消息

#### `LinearMessage`（msg）— 直线轨迹

| 字段 | 类型 | 说明 |
|------|------|------|
| `endpoint` | `geometry_msgs/Pose` | 直线终点（单臂或双臂左臂） |
| `right_endpoint` | `geometry_msgs/Pose` | 双臂模式下右臂直线终点 |
| `max_linear_*` / `max_angular_*` | `float64` | 线运动约束（`m/s`, `m/s²`, `m/s³`）/ 角运动约束（`rad/s`, `rad/s²`, `rad/s³`） |
| `duration` | `float64` | 时间模式下的运动总时长（秒） |
| `time_mode` | `bool` | `true` 为时间模式；`false` 为参数约束模式 |
| `frame_id` | `string` | 目标参考坐标系 ID |
| `arm_name` | `string` | 目标机械臂：`"left"` / `"right"` / `"both"` |
| `ik_type` | `string` | IK 求解类型：`"BFGS"` / `"DLS"` / `"AUTO"` |

#### `CircleMessage`（msg）— 圆弧轨迹

| 字段 | 类型 | 说明 |
|------|------|------|
| `midpoint` / `endpoint`（及 `right_*`） | `geometry_msgs/Pose` | 三点法参数：起点由机器人当前位置确定，消息提供中间点与终点 |
| `center` / `axis` / `rotate_angle`（及 `right_*`） | `Point` / `Vector3` / `float64` | 参数法参数：圆心位置、旋转轴单位向量与旋转角度（弧度） |
| `max_linear_*` / `max_angular_*` | `float64` | 线/角运动约束（同直线，单位 `m/s*` / `rad/s*`） |
| `duration` | `float64` | 时间模式下的运动总时长（秒） |
| `use_three_point_method` | `bool` | `true` 为三点法；`false` 为参数法 |
| `use_slerp_for_orientation` | `bool` | 姿态插值：`true` 为球面插值（SLERP）；`false` 为线性插值 |
| `time_mode` | `bool` | `true` 为时间模式；`false` 为参数约束模式 |
| `frame_id` / `arm_name` / `ik_type` | `string` | 含义同 `LinearMessage`，其中 `ik_type` 另支持 `"SDK"` |

### 执行接口

| 接口 | 类型 | 请求 / Goal | 结果与反馈要点 |
|------|------|-------------|----------------|
| `ExecuteLinear` | srv | `LinearMessage` | `success`, `message`, `estimated_duration` |
| `ExecuteLinear` | action | `LinearMessage` | 结果另含 `actual_duration`；反馈 `progress`, `elapsed_time`, `remaining_time` |
| `ExecuteCircle` | srv | `CircleMessage` | `success`, `message`, `estimated_duration` |
| `MovecUseIK` | srv / action | `CircleMessage` | srv 返回预估时长；action 另含 `actual_duration` 及实时进度反馈 |

**共享位姿话题路由机制**：`left_target/stamped`、`right_target/stamped`（`PoseStamped`）及 `dual_target/stamped`（`nav_msgs/Path`）由控制器内唯一的 `PoseBasedReferenceManager` 订阅并复用同一份 TF buffer：
- **OCS2 模式下**：作为笛卡尔 MoveL 目标轨迹执行。
- **MOVEJ 模式下（分体 `ocs2_arm_controller` 且启用 `lina_planning`）**：自动转换为 `LinearMessage` 并委托 `StateMoveJ::startLinearTrajectory` 执行（lina MoveL + 逐点 IK）；若速度/加速度/加加速度留空则采用控制器的 `cartesian_defaults`。
- **MOVEJ 其它场景**：`ocs2_wbc_controller` 与 RViz Joint 面板直接走关节空间控制（ATM 在该模式下隐藏可拖手臂 marker；未编译 `lina_planning` 时，MOVEJ 侧对 stamped 话题保持空闲）。

### 多路点笛卡尔平滑轨迹（对等 `JointTrajectory`）

统一通过 `<controller>/cartesian_trajectory` Action 下发单/双臂连续笛卡尔路点：
- **OCS2 模式下**（`ocs2_arm_controller` / `ocs2_wbc_controller`）：由 `PoseBasedReferenceManager` 规划并写入 OCS2 目标轨迹，空列表表示该臂保持原参考轨迹，支持双臂异步拼接与双臂耦合。
- **MOVEJ 模式下**（分体 `ocs2_arm_controller` 且启用 IK）：委托 `StateMoveJ` → `CartesianTrajectoryManager` 规划并逐点 IK 执行。
- **完整版与降级版**：启用 `lina_planning` 时使用 SE(3) 多点自动平滑（$C^2$ 拐角过渡 + S 曲线时间参数化）；未编译 `lina_planning` 的公开版本自动降级为 `LINEAR` 插值（按位姿距离比例或 `time_from_start` 分配各段时长，位置线性 + 姿态 SLERP，途经点不停顿、忽略 `blend_ratio_percent`，与 `JointTrajectory` 无 `lina_planning` 降级机制一致；`time_mode=false` 约束模式需要 `lina_planning`）。

#### `CartesianWaypoint`（msg）

| 字段 | 类型 | 说明 |
|------|------|------|
| `pose` | `geometry_msgs/PoseStamped` | 目标末端位姿（支持各自 `header.frame_id`，规划前统一 TF 转换到 base frame） |
| `blend_ratio_percent` | `float64` | 显式启用时的拐角平滑比例，范围 `[0, 1]`；`0` 表示在该点精确停驻，首末点自动为 `0` |
| `max_linear_*` / `max_angular_*` | `float64` | 逐段线/角运动上限（`m/s*` / `rad/s*`）；`<= 0` 时回退控制器参数 `movel_max_*`（或 MOVEJ `cartesian_defaults`） |
| `time_from_start` | `builtin_interfaces/Duration` | 自起点起的累计到达时间；全零表示未指定；指定值须非负且非递减（正时间增量伴随零位移则执行定时停留） |

#### `CartesianTrajectory`（action）

| 部分 | 字段 | 说明 |
|------|------|------|
| Goal | `left_waypoints`, `right_waypoints` | 左/右臂 `CartesianWaypoint[]` 路点序列；空列表表示该臂保持当前参考轨迹不动 |
| Goal | `use_waypoint_blend_ratio` | 平滑比例来源：`false`（默认）读取控制器 `movel_trajectory_blend_ratio` 快照（默认 `0.1`）；`true` 使用各路点的 `blend_ratio_percent`（含显式 `0` 关闭转接） |
| Goal | `time_mode` | `true` 启用定时轨迹；`false` 启用速度/加速度/加加速度约束模式 |
| Goal | `trajectory_duration` | 总时长（秒，`0` 表示未指定，与逐点 `time_from_start` 二选一；两者均留空则回退 `movel_trajectory_duration`） |
| Goal | `ik_type` | MOVEJ+IK 模式下可选 IK 求解器（`"DLS"` / `"BFGS"` / `"AUTO"`，空字符串走默认；OCS2 模式忽略） |
| Result | `success`, `message`, `planned_duration`, `actual_duration` | 执行结果与规划/实际耗时 |
| Feedback | `progress`, `elapsed_time`, `remaining_time` | 执行进度、已耗时与剩余时间 |

---

## 4. 关节空间轨迹

### `JointWaypoint`（msg）

单个关节路点描述（用于 MoveJ / SpeedJ）。

| 字段 | 类型 | 说明 |
|------|------|------|
| `position` | `float64[]` | 目标关节位置（MoveJ） |
| `velocity` | `float64[]` | 目标关节速度（SpeedJ） |
| `blend_ratio_percent` | `float64` | 显式启用时的多段平滑转接比例，范围 `[0, 1]` |
| `max_velocity` / `max_acceleration` / `max_jerk` | `float64[]` | 各关节规划上限；字段为空或长度不匹配时回退至控制器参数 `movej_max_velocity` / `movej_max_acceleration` / `movej_max_jerk`（默认 `2.0` / `4.0` / `20.0`） |
| `time_from_start` | `builtin_interfaces/Duration` | 自真实轨迹起点起的累计到达时间；全零表示未指定；指定值须非负且非递减（相邻相同时间仅允许相同关节位置并自动跳过，正时间增量伴随零位移则执行定时停留） |

### `JointTrajectory`（action）

| 部分 | 字段 | 说明 |
|------|------|------|
| Goal | `joint_names`, `waypoints` | 关节名列表与 `JointWaypoint[]` 路点序列 |
| Goal | `use_waypoint_blend_ratio` | 转接比例来源：`false`（默认）在规划开始时读取控制器 `movej_trajectory_blend_ratio` 快照；`true` 采用各路点的 `blend_ratio_percent`（含显式设为 `0` 以关闭转接） |
| Goal | `time_mode` | `true` 启用定时轨迹；`false` 启用参数约束模式（仅 DOUBLES 规划器） |
| Goal | `movej_trajectory_duration` | 总时长（秒，`0` 表示未指定）；正值会持久写入控制器 `movej_trajectory_duration` 参数 |
| Result | `success`, `message`, `planned_duration`, `actual_duration` | 执行结果与规划/实际耗时 |
| Feedback | `progress`, `elapsed_time`, `remaining_time` | 执行进度、已耗时与剩余时间 |

**规划调度规则**：
- **定时模式（`time_mode=true`）**：总时长 `movej_trajectory_duration` 与逐点非零 `time_from_start` 二选一指定。仅提供正的总时长时统一分配各段时长并持久化更新参数；仅提供有效累计时间时直接按时间差规划且保持参数原值；两者均留空则沿用控制器当前总时长。
- **约束模式（`time_mode=false`）**：由 DOUBLES 规划器根据速度/加速度/加加速度上限自动规划，各路点 `time_from_start` 保持全零。
- **平滑转接规则**：启用逐点 `use_waypoint_blend_ratio=true` 仅对本次轨迹生效，同时保持控制器 ROS 参数不变；转接平滑仅在 DOUBLES 规划器的非停留边界启用，`linear` 与 `tanh` 规划器保持点到点直通。客户端如需保留显式转接比例（包括零），应将 `use_waypoint_blend_ratio` 设为 `true`。

---

## 5. 运动学求解

### `KinematicsService`（srv）

正运动学（FK）与逆运动学（IK）同步求解服务。

| 部分 | 字段 | 类型 | 说明 |
|------|------|------|------|
| Request | `operation_type` | `string` | `"fk"`（正运动学）或 `"ik"`（逆运动学） |
| Request | `arm_type` | `string` | `"left"` / `"right"` / `"both"` |
| Request | `solver_type` | `string` | `"dls"`（阻尼最小二乘）/ `"bfgs"`（BFGS 优化）/ `"auto"`（默认，优先自动选择并支持失败回退） |
| Request | `joint_angles` | `float64[]` | FK 输入关节角或 IK 初始猜测（单臂 7 关节，双臂 14 关节：左 7 + 右 7） |
| Request | `target_poses` | `geometry_msgs/Pose[]` | IK 目标位姿（单臂 1 个，双臂 2 个：左、右） |
| Request | `max_iterations` / `tolerance` / `dls_damping` / `enable_random_restart` | `int32` / `float64` / `bool` | IK 求解参数（默认：`100` / `1e-6` / `0.01` / `false`） |
| Response | `success`, `message` | `bool` / `string` | 求解状态与说明 |
| Response | `result_poses` / `result_joint_angles` | `Pose[]` / `float64[]` | FK 输出位姿（单臂 1 / 双臂 2）或 IK 输出关节角 |
| Response | `used_solver`, `iterations`, `final_error`, `computation_time_ms`, `is_out_of_range`, `additional_info` | `string` / `int32` / `float64` / `bool` | 实际求解器、迭代次数、最终误差、耗时（ms）、工作空间越界标志及附加信息 |

---

## 6. 腰部姿态

### `WaistLiftingPose`（action）

| 部分 | 字段 | 说明 |
|------|------|------|
| Goal | `mode` | `MODE_ABSOLUTE=0` / `MODE_RELATIVE=1` |
| Goal | `x`, `z`, `phi` | 目标腰部位姿参数 |
| Result | `reachable`, `success`, `planned_x`, `planned_z`, `planned_phi`, `message`, `error_code` | 含可达性、规划位姿与错误码 |
| Feedback | `progress` | 执行进度 |

错误码常量：`ERROR_NONE=0`、`INVALID_MODE=1`、`CONTROLLER_NOT_READY=2`、`UNREACHABLE=3`、`RUNTIME_FAILED=4`、`CANCELED=5`。
