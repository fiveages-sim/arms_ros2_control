# arms_ros2_control_msgs

ROS 2 接口包：[`arms_ros2_control`](../..) 系统所使用的 **msg / srv / action** 定义。按使用逻辑分类如下。

---

## 1. 遥操（Teleop）

两套并行契约（本阶段不合并）：

| 路径 | 修改（command） | 反馈（status） | 谁发反馈 |
|------|-----------------|----------------|----------|
| 手柄 / 键盘 | `control_input`（`Inputs`）等 | `teleop_mode`（`TeleopMode`） | `joystick_teleop` / `keyboard_teleop` |
| 事件总线（VR / 脚踏 / 外骨骼） | `teleop/controller_state`（`Int32` 事件码） | `teleop/mode_state`（`TeleopModeState`） | `VrSession`（ATM） |

**分工**：改模式发修改链路；看当前模式只订反馈链路。灵巧手 / UI **不要**把 `teleop/controller_state` 当模式源。修改与反馈均为**相对话题**，落在机器人 namespace下（如 `/robot_a/teleop/...`），同场景多机互不串扰。

> 注意：ATM 的 VR/光学/镜像输入当前仍订阅根命名空间绝对话题 `/teleop/*`（见 `VrInput.cpp`、`VrRuntime.cpp`、`VrSession.cpp`）；`teleop/mode_state` 反馈为相对话题。多机命名空间部署时事件总线修改链路暂不会跨 ns 到达 ATM，统一命名空间留待后续任务。

### `Inputs`（msg）

高频增量控制（如 topic `control_input`）。

| 字段 | 类型 | 说明 |
|------|------|------|
| `x`, `y`, `z` | `float32` | 位置增量 |
| `roll`, `pitch`, `yaw` | `float32` | 姿态增量 |
| `target` | `int32` | 目标臂：`1` 左臂，`2` 右臂 |
| `hand_command` | `float32` | 夹爪：`NaN` 无命令；`0` 闭合 / `1` 张开；其它为 `0~1` 开合比例 |

### `TeleopMode`（msg）

手柄 / 键盘遥操模式快照（topic `teleop_mode`）。建议 QoS：`Reliable` + `TransientLocal`；启动发一次，激活状态 / 模式 / 镜像 / 速度切换时再发。目标臂不在此消息中，请读 `Inputs.target`。

| 字段 | 类型 | 说明 |
|------|------|------|
| `stamp` | `builtin_interfaces/Time` | 发布时间戳（`sec` + `nanosec`） |
| `active` | `bool` | 是否激活：joystick 需右摇杆按下启用后才为 `true`；keyboard 始终为 `true` |
| `control_mode` | `uint8` | `CONTROL_ARM=0` / `CONTROL_CHASSIS=1` |
| `mirror_movement` | `bool` | 镜像开关 |
| `speed_level` | `int32` | 档位：keyboard `1~10`；joystick `0`=LOW / `1`=HIGH |
| `speed_scale` | `float32` | 实际速度倍率 |

**分工**：界面用 `TeleopMode` 看手柄/键盘模式，用 `Inputs.target` 看当前目标臂。joystick 在底盘模式下可能暂停周期发 `Inputs`，界面应缓存最近一次 `target`。

### `TeleopModeState`（msg）

事件总线遥操模式锁存（topic `teleop/mode_state`，由 ATM 的 `VrSession`（`ModeReporter`）发布）。
VR 面键、脚踏板、外骨骼等只向同命名空间下的 `teleop/controller_state` 发修改事件；
状态变化后由本消息反馈「当前处于怎样的遥操模式」，与谁按下无关。

建议 QoS：`Reliable` + `TransientLocal`；启动发一次，字段变化再发。

| 字段 | 类型 | 说明 |
|------|------|------|
| `stamp` | `builtin_interfaces/Time` | 发布时间戳 |
| `enabled` | `bool` | 事件总线遥操作是否已使能 |
| `update_mode` | `bool` | 是否处于更新（TELEOP ON）模式 |
| `chassis_mode` | `bool` | 是否处于底盘遥控模式 |
| `yb_pause_semantics` | `bool` | 全身模式下 Y/B 是“暂停”还是“WBC 单臂禁用” |
| `left_arm_paused` / `right_arm_paused` | `bool` | 左右臂是否暂停 |
| `left_stick_plane` / `right_stick_plane` | `uint8` | 左右臂摇杆平面：`PLANE_XY` / `PLANE_Z_YAW` |
| `body_stick_plane` | `uint8` | 腰部左摇杆平面 |
| `body_right_stick_plane` | `uint8` | 腰部右摇杆平面（预留） |
| `left_gripper_percent_mode` / `right_gripper_percent_mode` | `bool` | 夹爪是否处于比例模式 |
| `mirror_movement` | `bool` | 镜像开关 |
| `mirror_profile` | `uint8` | `MIRROR_PROFILE_A` / `MIRROR_PROFILE_B` |
| `topology` | `uint8` | `TOPOLOGY_UNKNOWN` / `TOPOLOGY_SPLIT_BODY` / `TOPOLOGY_FULL_BODY` |

**消费约定**：灵巧手 / DualHand / UI 订同机器人命名空间下的 `teleop/mode_state`。
镜像读 `mirror_movement`；按需再读暂停、夹爪模式、`update_mode`、`topology`。
夹爪开合/比例命令仍走 `*/target_command` / `*/target_percent`，不由本消息下发。
不要把 `teleop/controller_state` 当模式源；WBC 约束（身体锁 / 臂使能等）请读
`WbcCurrentState`。

---

## 2. 全身控制状态（WBC）

`ocs2_wbc_controller` 能力与当前约束状态。

### `WbcCapability`（msg）

控制器具备哪些约束功能。

| 字段 | 类型 | 说明 |
|------|------|------|
| `has_mobile_base` | `bool` | 移动底盘 |
| `has_body_relative_constraint` | `bool` | 身体相对约束 |
| `has_waist_lock` | `bool` | 腰部锁定 |
| `has_head_coupling` | `bool` | 头部耦合 |
| `has_custom_joint_lock` | `bool` | 自定义关节锁定 |
| `has_bimanual_coupling` | `bool` | 双臂耦合 |
| `body_tracking_ee_enabled` | `bool` | 身体跟踪末端是否启用 |
| `head_tracking_ee_enabled` | `bool` | Head 6D 跟踪是否启用 |
| `head_midpoint_gaze_enabled` | `bool` | 双手末端中点注视能力 |
| `has_home_joint_reference` | `bool` | HOME 关节参考约束 |
| `base_tracking_enabled` | `bool` | 底盘平面跟随能力（移动底盘且外部世界 TF 可用） |

### `WbcCurrentState`（msg）

当前约束模式（常量 + 状态字段）。

| 字段 | 类型 | 取值 |
|------|------|------|
| `base_state` | `uint8` | `BASE_LOCKED=0` / `BASE_UNLOCKED=1` / `BASE_TRACKING=2` |
| `body_state` | `uint8` | `BODY_FREE=0` / `VERTICAL=1` / `TRACKING=2` / `LOCKED=3` / `CUSTOM_LOCKED=5`（4 为旧锁头值，不再发布） |
| `bimanual_state` | `uint8` | `BIMANUAL_INDEPENDENT=0` / `BIMANUAL_COUPLED=1` |
| `left_arm_state` / `right_arm_state` | `uint8` | `ARM_DISABLED=0` / `ARM_ENABLED=1` |
| `home_joint_reference_enabled` | `bool` | HOME 关节参考约束是否打开 |

---

## 3. 笛卡尔轨迹（直线运动 / 圆弧）

末端空间规划与执行：消息描述目标，服务同步下发，action 带进度反馈。

### 参数消息

#### `LinearMessage`（msg）— 直线

| 字段 | 类型 | 说明 |
|------|------|------|
| `endpoint` | `geometry_msgs/Pose` | 直线终点 |
| `right_endpoint` | `geometry_msgs/Pose` | 双臂右臂终点 |
| `max_linear_*` / `max_angular_*` | `float64` | 线/角速度、加速度、jerk 上限 |
| `duration` | `float64` | 时间模式下运动时长 |
| `time_mode` | `bool` | `true` 时间模式；`false` 参数约束 |
| `frame_id` | `string` | 坐标系 |
| `arm_name` | `string` | `"left"` / `"right"` / `"both"` |
| `ik_type` | `string` | `"BFGS"` / `"DLS"` / `"AUTO"` |

#### `CircleMessage`（msg）— 圆弧

| 字段 | 类型 | 说明 |
|------|------|------|
| `midpoint` / `endpoint`（及 `right_*`） | `geometry_msgs/Pose` | 三点法 |
| `center` / `axis` / `rotate_angle`（及 `right_*`） | Point / Vector3 / float64 | 参数法 |
| `max_linear_*` / `max_angular_*` | `float64` | 运动约束 |
| `duration` | `float64` | 时间模式时长 |
| `use_three_point_method` | `bool` | `true` 三点法；`false` 参数法 |
| `use_slerp_for_orientation` | `bool` | 姿态球面插值 |
| `time_mode` | `bool` | 时间模式 / 参数约束 |
| `frame_id` / `arm_name` / `ik_type` | `string` | 同直线；`ik_type` 另含 `"SDK"` |

### 执行接口

| 接口 | 类型 | 请求 / Goal | 结果要点 |
|------|------|-------------|----------|
| `ExecuteLinear` | srv | `LinearMessage` | `success`, `message`, `estimated_duration` |
| `ExecuteLinear` | action | `LinearMessage` | 另含 `actual_duration`；反馈 `progress` / 时间 |
| `ExecuteCircle` | srv | `CircleMessage` | `success`, `message`, `estimated_duration` |
| `MovecUseIK` | srv / action | `CircleMessage` | srv 同圆；action 另含实际时长与进度反馈 |

**共享话题（非 action）**：`left_target/stamped` / `right_target/stamped`（`geometry_msgs/PoseStamped`）以及 `dual_target/stamped`（`nav_msgs/Path`）由控制器内 **唯一** 的 `PoseBasedReferenceManager` 订阅（共用其 TF buffer）。**OCS2** 下做笛卡尔 MoveL；**MOVEJ** 仅在 `ocs2_arm_controller`（且编译了 `lina_planning`）时转给 `StateMoveJ`，内部转成 `LinearMessage` 再走与 `execute_linear` 相同的 `startLinearTrajectory`（lina MoveL + 逐点 IK）。`ocs2_wbc_controller` 的 MOVEJ 不消费 stamped，ATM 也不显示可拖手臂 marker。vel/acc/jerk 留空时用控制器 `cartesian_defaults`。无 `lina_planning` 时 MOVEJ 侧为 no-op。RViz Joint 面板 MOVEJ 不发 stamped，只发关节数组。

### 路径点序列

按 `nav_msgs/Path` 下发笛卡尔路径（非单段直线/圆弧参数）。

| 接口 | 类型 | 请求要点 | 响应要点 |
|------|------|----------|----------|
| `ExecutePath` | srv | 左右臂 `Path` + `trajectory_duration` | `success`, `message`, `estimated_duration` |
| `CartesianPath` | srv | 左右 `Path` + `duration` | 同上 |

---

## 4. 关节空间轨迹

### `JointWaypoint`（msg）

单路点（movej / speedj）。

| 字段 | 类型 | 说明 |
|------|------|------|
| `position` | `float64[]` | 目标关节位置 |
| `velocity` | `float64[]` | 关节速度 |
| `blend_ratio_percent` | `float64` | 显式启用时的转接比例 `0~1` |
| `max_velocity` / `max_acceleration` / `max_jerk` | `float64[]` | 规划上限；空或长度不匹配时，控制器用 `movej_max_velocity` / `movej_max_acceleration` / `movej_max_jerk`（默认 2.0 / 4.0 / 20.0，与 lina 关节默认一致） |
| `time_from_start` | `builtin_interfaces/Duration` | 从真实轨迹起点到该目标的累计到达时间；全零表示未指定 |

### 执行接口

| 接口 | 类型 | 请求 / Goal | 结果要点 |
|------|------|-------------|----------|
| `JointTrajectory` | action | `joint_names` + `JointWaypoint[]` + `time_mode` + `movej_trajectory_duration` | 另含 `actual_duration`；反馈进度与时间 |

`time_mode` 和 `movej_trajectory_duration` 现在位于 Goal 层。时间模式需显式设为 true：
总时长为正且路点时间全零时统一分配段时间，并持久更新控制器
`movej_trajectory_duration`；仅提供非负且非递减的累计时间时按差值规划，不改参数。
两者皆空则沿用控制器总时长，两者同时提供则拒绝。
累计时间相同只允许相同位置并跳过；正时间零位移执行定时停留。
约束模式仅支持 DOUBLES，所有时间必须未提供（零值）。
旧 JointTrajectory Service 类型和公共实现已删除。旧路点字段不兼容，须重新构建所有依赖并迁移客户端。


---

## 5. 运动学求解

### `KinematicsService`（srv）

正/逆运动学（FK / IK）。

**请求**：`operation_type`（`"fk"` / `"ik"`）、`arm_type`（`"left"` / `"right"` / `"both"`）、`solver_type`（`"dls"` / `"bfgs"` / `"auto"`）、`joint_angles`、`target_poses`，以及迭代/容差等 IK 参数。

**响应**：`success`、`message`、`result_poses` / `result_joint_angles`，以及求解器名、迭代次数、误差、耗时、是否超工作空间等。

---

## 6. 腰部姿态

### `WaistLiftingPose`（action）

| 部分 | 字段 | 说明 |
|------|------|------|
| Goal | `mode` | `MODE_ABSOLUTE=0` / `MODE_RELATIVE=1` |
| Goal | `x`, `z`, `phi` | 目标腰部位姿参数 |
| Result | `reachable`, `success`, `error_code`, … | 含规划结果与错误码 |
| Feedback | `progress` | 执行进度 |

错误码常量：`ERROR_NONE`、`INVALID_MODE`、`CONTROLLER_NOT_READY`、`UNREACHABLE`、`RUNTIME_FAILED`、`CANCELED`。

---

## 依赖

- `builtin_interfaces`（`TeleopMode.stamp` / `TeleopModeState.stamp`）
- `std_msgs`
- `geometry_msgs`
- `nav_msgs`

### 头部模式

`WbcCurrentState.head_state`：`HEAD_DISABLED=0`（禁用）、`HEAD_TRACKING=1`（追踪）、`HEAD_GAZE=2`（注视双手末端中点）、`HEAD_FORWARD=3`（原锁头的头腰联动及腰部约束）。

`body_state` 回报选择的身体模式。朝前期间由原锁头约束覆盖身体模式；退出朝前后恢复该身体选择。面板在朝前期间禁用身体下拉框，身体 marker 同时隐藏。身体模式不再提供「锁头」。

`WbcCapability.head_midpoint_gaze_enabled` 表示已配置中点注视能力。`head_midpoint_gaze_active` 仅在 `HEAD_GAZE` 生效时为真，与身体自定义模式无关；该字段表示任务激活，不保证已对准或目标可达。`HEAD_DISABLE` 也会停止注视。

消息升级后须重新构建并统一重启发布端和订阅端；OCS2 的 `ModeSchedule.mode_sequence` 和 `MpcObservation.mode` 已扩为 `uint16`，以容纳四种头部状态。

### Action 路点转接默认值

`JointTrajectory.Goal.use_waypoint_blend_ratio=false`（默认）时，在实际开始规划时读取控制器
`movej_trajectory_blend_ratio`，作为本次轨迹的默认值。为 `true` 时使用各路点的
`blend_ratio_percent`（范围 `[0, 1]`），其中 `0` 显式关闭转接。
逐点覆盖不修改 ROS 参数；该规则与总时长/逐点累计时间选择无关。
只有 DOUBLES 使用转接比例，linear/tanh 不使用；停留边界不转接。
旧客户端若需保留显式比例（包括零），必须在 Goal 上设置新布尔字段为 `true`。
消息定义发生变化，需重建消息包、公共库及相关控制器/客户端，并重启并重新 source 工作空间。
