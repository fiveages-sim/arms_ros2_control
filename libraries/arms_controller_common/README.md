# Arms Controller Common Library

为机械臂控制器提供共享 FSM（有限状态机）机制的通用库，包含 StateMoveJ、StateHome、StateHold、腰部运动规划、关节限位管理、插值、重力补偿等基础组件。

---

## 目录结构

```
arms_controller_common/
├── include/arms_controller_common/
│   ├── FSM/
│   │   ├── FSMState.h                  # FSM 基类
│   │   ├── StateHome.h                 # Home 状态（多构型）
│   │   ├── StateHold.h                 # Hold 状态（位置保持）
│   │   └── StateMoveJ.h                # MoveJ 状态（关节空间运动）
│   ├── CtrlInterfaces.h                # 控制接口聚合结构体
│   └── utils/
│       ├── GravityCompensation.h       # 基于 Pinocchio 的静态重力补偿
│       ├── Interpolation.h             # tanh/linear 插值
│       ├── JointTrajectoryManager.h    # 多路点轨迹管理
│       ├── JointLimitsManager.h        # URDF 关节限位解析与检查
│       ├── WaistLiftingPlaner.h        # 腰部升降/转向运动规划
│       ├── FSMCommandPublisher.h       # FSM 命令发布工具
│       ├── FSMStateTransitionValidator.h
│       ├── SharedPublishers.h
│       └── AngleUtils.h
├── src/
│   ├── FSM/
│   │   ├── StateHome.cpp
│   │   ├── StateHold.cpp
│   │   └── StateMoveJ.cpp
│   └── utils/
│       ├── GravityCompensation.cpp
│       ├── JointTrajectoryManager.cpp
│       ├── JointLimitsManager.cpp
│       └── WaistLiftingPlaner.cpp
├── CMakeLists.txt
└── package.xml
```

---

## 功能特性

| 组件 | 功能 |
|---|---|
| `FSMState` | 统一的有限状态机基类接口 |
| `StateHome` | 支持最多 10 个预设构型，平滑插值到目标构型 |
| `StateHold` | 保持关节当前位置，可选重力补偿 |
| `StateMoveJ` | 关节空间运动，支持单目标、轨迹、关节前缀局部控制 |
| `GravityCompensation` | 基于 Pinocchio 的静态力矩计算（MIX 控制模式） |
| `JointTrajectoryManager` | 多路点轨迹的时间分配与插值执行 |
| `JointLimitsManager` | 从 URDF 解析关节限位，自动截断越界目标 |
| `WaistLiftingPlaner` | 腰部升降（位置和速度）、转向运动规划 |

---

## ROS 2 参数

`basic_joint_controller` 与 `ocs2_arm_controller` 共用本库的 Home / Hold / MoveJ 参数。各控制器 README 只补充包专有项；此处给出共享项及**生效时机**。

**ros2_control 公共参数**（`joints`、`update_rate`、`command_interfaces`、`state_interfaces`，以及可选的 `command_prefix`）属于 `controller_interface::ControllerInterface` / `controller_manager`，在控制器加载时读取（**仅启动**）。修改它们需要卸载并重新加载控制器，不必在每个控制器 README 里完整复述。详见 [ros2_control ControllerInterface](https://control.ros.org/jazzy/doc/ros2_control/controller_interface/doc/userdoc.html)。

**生效时机**

| 标记 | 含义 |
|---|---|
| **运行时** | `ros2 param set` 后无需重启控制器。本库通过 `StateHome::updateParam` / `StateMoveJ::updateParam` 在**下一次进入该状态或下一条匹配命令**时 `get_parameter` 重读；不是 `add_on_set_parameters_callback` 的即时回调。 |
| **仅启动** | 在 `on_init` / 构造 / 首次创建规划器时写入成员，之后不再读取。 |
| **未核实** | 已声明，但没有回调也没有清晰的重读路径（不要按动态参数使用）。 |

### Home（`StateHome::updateParam`，进入 HOME 或切换构型时重读）

| 参数 | 默认值 | 生效时机 | 说明 |
|---|---|---|---|
| `home_1` … `home_10` | （YAML 提供） | 仅启动 | 预设构型；`init()` 从参数覆盖加载，之后不再重读 |
| `home_duration` | `3.0` | 运行时 | 插值时长（秒） |
| `home_interpolation_type` | `"linear"`（`auto_declare`） | 运行时 | `"tanh"` / `"linear"` / `"doubles"` / `"none"` |
| `home_tanh_scale` | `3.0` | 运行时 | tanh 曲线尺度 |
| `home_max_velocity` | `2.0` | 运行时 | 速度上限 |
| `home_max_acceleration` | `4.0` | 运行时 | 加速度上限 |
| `home_max_jerk` | `20.0` | 运行时 | jerk 上限 |
| `switch_command_base` | `100` | 仅启动 | HOME 内切换构型的 FSM 命令基值（构造时读取一次） |

### MoveJ（`StateMoveJ::updateParam`，进入 MOVEJ 或下一条关节目标/轨迹时重读）

| 参数 | 默认值 | 生效时机 | 说明 |
|---|---|---|---|
| `movej_duration` | `3.0` | 运行时 | 单目标时长下限（秒）；`none` / `servo` 不按此时长插值 |
| `movej_interpolation_type` | `"linear"`（`auto_declare`） | 运行时 | `"tanh"` / `"linear"` / `"doubles"` / `"none"` / `"servo"` |
| `movej_tanh_scale` | `3.0` | 运行时 | tanh 曲线尺度 |
| `movej_trajectory_duration` | `3.0` | 运行时 | 多路点轨迹默认总时长 |
| `movej_trajectory_blend_ratio` | `0.0`（basic）/ `0.2`（ocs2） | 运行时 | 路点融合比例 |
| `movej_max_velocity` | `2.0` | 运行时 | 速度上限 |
| `movej_max_acceleration` | `4.0` | 运行时 | 加速度上限（doubles / servo） |
| `movej_max_jerk` | `20.0` | 运行时 | jerk 上限（doubles / servo） |
| `movej_auto_extend_duration` | `true` | 运行时 | 超限时是否自动拉长 duration |
| `head_joints` / `body_joints` / `left_joints` / `right_joints` | `[]`（控制器 `auto_declare`） | 仅启动 | 各控制器在构造 MoveJ 之前声明，只处理本控制器的 `joints`。控制器名已经对应单一类别时，把本控制器关节写入该类别。`ocs2_wbc_controller` 和 `ocs2_arm_controller` 保留 yaml 里的名单；没写的按名字规则填入：`body` / `lift_joint` 归身体，`head` 归头部，`left` / `right` 前缀归左右臂。关节面板从运行中的控制器读取这些参数。`StateMoveJ` 只读这些参数 |

腰部运动中，仅 `waist_lifting_duration` 在每次腰部位置规划时重读（**运行时**）。`waist_lifting_type`、默认速度三元组、杆长/方向等在 `setWaistLiftingPlaner()` **首次创建规划器**时读取，之后不再更新（**仅启动**）。`waist_lifting_enabled` 与绝对 TF 坐标系由各控制器在 `on_init` 读取（**仅启动**）。

---

## StateHome

StateHome 支持最多 10 个预设构型（`home_1`、`home_2`、…），通过 FSM 命令动态切换。

### 从参数自动加载（推荐）

```cpp
// 在 on_init() 中调用，需要 auto_declare 支持
auto state_home = std::make_shared<arms_controller_common::StateHome>(
    ctrl_interfaces_, gravity_comp, node_);

state_home->init([this](const std::string& name, const std::vector<double>& default_val) {
    return this->auto_declare<std::vector<double>>(name, default_val);
});
```

### 手动设置

```cpp
state_home->setHomeConfigurations({
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},   // home_1 / index 0
    {0.5, 0.5, 0.5, 0.5, 0.5, 0.5},   // home_2 / index 1
});
```

### 访问构型（供其他模块使用）

```cpp
// 获取指定索引的构型（用于 target_command/target_percent）
std::vector<double> config = state_home->getConfiguration(0);  // 0-based
```

### 构型切换命令

通过 FSM 命令切换（`switch_command_base` 默认为 100）：

| 命令值 | 效果 |
|---|---|
| `switch_command_base` | 循环到下一个构型 |
| `switch_command_base + 1` | 切换到构型 0 |
| `switch_command_base + 2` | 切换到构型 1 |
| … | … |

---

## StateHold

保持关节当前位置。可选接入 `GravityCompensation` 以在 MIX 控制模式下输出补偿力矩。

```cpp
auto state_hold = std::make_shared<arms_controller_common::StateHold>(
    ctrl_interfaces_, gravity_comp, node_);
```

---

## StateMoveJ

关节空间运动状态，是控制器中最常用的状态。

### 创建

```cpp
auto state_movej = std::make_shared<arms_controller_common::StateMoveJ>(
    ctrl_interfaces_, node_, joint_names_, gravity_comp);
```

### 订阅关节目标话题

```cpp
// 订阅单一话题（适用于单关节组控制器）
state_movej->setupSubscriptions("target_joint_position");

// 订阅带前缀的话题（left/right/body），适用于全身控制器
state_movej->setupSubscriptions("target_joint_position", /*enable_prefix_topics=*/true);
// 自动创建：/target_joint_position
//           /left/target_joint_position
//           /right/target_joint_position
//           /body/target_joint_position
```

### 订阅关节轨迹话题

```cpp
state_movej->setupTrajectorySubscription("target_joint_trajectory");
```

### 注册关节轨迹 Action

```cpp
state_movej->setupJointTrajectoryAction("joint_trajectory_with_para");
```

### 编程方式设置目标（线程安全）

```cpp
// 设置所有关节目标
state_movej->setTargetPosition({0.1, 0.2, 0.3, 0.0, 0.0, 0.0});

// 只设置指定前缀的关节（其余关节保持当前位置）
state_movej->setTargetPosition("left", {0.1, 0.2, 0.3});
```

### 关节限位

```cpp
// 从 URDF 自动解析限位（推荐在 robot_description 回调中调用）
state_movej->updateJointLimitsFromURDF(robot_description_xml);

// 或提供自定义限位检查回调（e.g. 从 Pinocchio 模型获取）
state_movej->setJointLimitChecker(
    [this](const std::vector<double>& pos) -> std::vector<double> {
        return my_pinocchio_model_.clampJointLimits(pos);
    });
```

### 腰部运动（需先初始化 WaistLiftingPlaner）

```cpp
// 位置控制：腰部局部坐标系相对移动 [dx, dz]
state_movej->moveWaistLifting(Eigen::Vector3d(0.0, 0.05, 0.0));

// 速度系数控制（-1.0~1.0，0.0 停止）
state_movej->setWaistLiftingFactor(0.5);   // 上升
state_movej->setWaistTurningFactor(-0.3);  // 左转

// 开关命令（0=停止, 1=上升, 2=下降）
state_movej->setWaistLiftingCommand(1);
```

---

## GravityCompensation（重力补偿）

仅在 MIX 控制模式（`position + velocity + effort + kp + kd` 接口）下生效。

### 从 URDF 文件创建

```cpp
auto gravity_comp = std::make_shared<arms_controller_common::GravityCompensation>(
    "/path/to/robot.urdf");
```

### 从已有 Pinocchio 模型创建（避免重复加载）

```cpp
// 适用于 ocs2_arm_controller，复用 OCS2 已加载的模型
const auto& model = ctrl_comp_->interface_->getPinocchioInterface().getModel();
auto gravity_comp = std::make_shared<arms_controller_common::GravityCompensation>(model);
```

---

## 控制模式自动检测

库根据硬件接口自动选择控制模式：

| 模式 | 接口要求 | 重力补偿 |
|---|---|---|
| **POSITION** | 仅 `position` 命令接口 | 不生效 |
| **MIX** | `position + velocity + effort + kp + kd` | 自动输出补偿力矩 |

---

## FSM 状态转换命令

| 命令值 | 效果 |
|---|---|
| `1` | 切换到 HOME |
| `2` | 切换到 HOLD |
| `3` | 切换到 MOVEJ（或具体控制器定义的运动状态） |
| `>= switch_command_base` | HOME 状态内切换构型 |

---

## 集成示例

### Basic Joint Controller（位置控制）

```cpp
#include "arms_controller_common/FSM/StateHome.h"
#include "arms_controller_common/FSM/StateHold.h"
#include "arms_controller_common/FSM/StateMoveJ.h"

// on_init()
state_home_  = std::make_shared<StateHome>(ctrl_interfaces_, nullptr, node_);
state_hold_  = std::make_shared<StateHold>(ctrl_interfaces_, nullptr, node_);
state_movej_ = std::make_shared<StateMoveJ>(ctrl_interfaces_, node_, joint_names_);
state_home_->init([this](auto name, auto def){ return auto_declare<std::vector<double>>(name, def); });

// on_configure()
state_movej_->setupSubscriptions("target_joint_position");
state_movej_->setupTrajectorySubscription();
state_movej_->setupJointTrajectoryAction("joint_trajectory_with_para");
```

### OCS2 Arm Controller（MIX 控制 + 重力补偿）

```cpp
#include "arms_controller_common/FSM/StateHome.h"
#include "arms_controller_common/FSM/StateHold.h"
#include "arms_controller_common/utils/GravityCompensation.h"

// 复用 OCS2 的 Pinocchio 模型，避免重复加载 URDF
const auto& model = ctrl_comp_->interface_->getPinocchioInterface().getModel();
auto gravity_comp = std::make_shared<GravityCompensation>(model);

auto state_home = std::make_shared<StateHome>(ctrl_interfaces_, gravity_comp, node_);
auto state_hold = std::make_shared<StateHold>(ctrl_interfaces_, gravity_comp, node_);
```

---

## 依赖

- `hardware_interface`
- `controller_interface`
- `rclcpp` / `rclcpp_lifecycle`
- `std_msgs`, `trajectory_msgs`, `arms_ros2_control_msgs`
- `pinocchio`（重力补偿）
- `urdf`（关节限位解析）
- `eigen3`

---

## 构建

```bash
cd ~/ros2_ws
colcon build --packages-select arms_controller_common
```


## 运动中的目标替换与同步停车

HOME 配置切换和 MOVEJ 关节目标替换先校验新目标。以下停车流程针对非 servo 模式。数量错误、非有限值、缺失限位或超出
URDF 位置范围的目标直接拒绝，不改变当前运动及已有待执行目标。MOVEJ 关节目标不再自动
裁剪到边界。减速期间收到新的有效目标，只更新待执行目标，不重新启动停车；所有关节停止
后执行最新目标。

`JointSpeedStopPlanner` 使用公共分段常 jerk 减速进度，按初始速度比例映射各关节，
同时停止，避免腰部等耦合关节各自减速导致姿态变化。继承命令侧位置、速度、加速度；
当初始加速度与速度方向成比例时直接接入公共曲线。比例不兼容时，先以统一时长将
各关节加速度平滑降为零，再按过渡后的速度比例同步停车。这一过渡保持初始速度、
加速度均满足的线性关节约束，但不能保证任意非线性笛卡尔路径不变。
doubleS 输出优先使用解析速度和加速度；其他输出使用控制周期的命令差分估计。

普通单目标运动的限制按控制器配置，默认值如下（旋转关节分别为 rad/s、rad/s²、rad/s³）：

```yaml
ros__parameters:
  home_max_velocity: 2.0
  home_max_acceleration: 4.0
  home_max_jerk: 20.0
  movej_max_velocity: 2.0
  movej_max_acceleration: 4.0
  movej_max_jerk: 20.0
```

停车使用当前轨迹保存的限制，不会因接收新目标时读取参数而改变旧轨迹的停车限制。
HOME 的 doubleS 自动延长过短时长以满足这些限制；MOVEJ 的 doubleS 若关闭
`movej_auto_extend_duration` 且时长不足，会拒绝规划，不再通过压缩时间突破限制。

停车方案准备成功后才清除原轨迹。doubleS 停车若不满足位置/运动约束，则拒绝此次切换并
保留原运动。linear 等非 doubleS 路径按允许的最大 jerk 制动；若先触及位置限位，则在
首次触限时整组一起截停，并将所有关节内部速度、加速度置零，避免单关节停止后其他关节
继续运动破坏配合关系。初始加速度已超出制动限制时，会先以
最大 jerk 恢复到允许范围。触限截断允许命令导数不连续，只保证命令位置受限，不保证机械
关节没有跟踪误差或惯性超调。停车规划不再依赖是否编译了 lina_planning。

### MoveJ `servo` 实时关节跟随

设置控制器参数 `movej_interpolation_type: servo`，通过已有
`target_joint_position`（或 `/left`、`/right`、`/body`、`/head` 分组话题）持续发送关节位置。
此模式使用移植自 `rokae_ros2_control::DoubleSFilter` 的三阶状态反馈滤波器，
不依赖 lina_planning，也不为每条目标启动新的点到点轨迹。

```yaml
movej_interpolation_type: servo
movej_max_velocity: 2.0       # rad/s
movej_max_acceleration: 4.0   # rad/s²
movej_max_jerk: 20.0          # rad/s³
```

- 进入 MOVEJ 时，以最后下发的位置及命令侧速度、加速度初始化。
  在 MOVEJ 内修改插值模式后，下一条位置目标触发模式更新；切入 servo 的首个控制周期
  从最后下发的位置及命令侧速度、加速度初始化。限幅参数在初始化时载入，修改后重新进入模式生效。
- 同一 servo 会话中，新目标只覆盖目标位置，保留滤波器的 `q/dq/ddq`，不触发先减速再重规划。
  分组消息只更新对应关节，其他关节继续追踪各自最后的目标；初次进入时未指定的关节目标为进入位置。
- 现有位置消息不提供目标速度和加速度，因此两者均为 0，不做数值微分或预测。
  `movej_duration` 和 `movej_auto_extend_duration` 不用于 servo；到位后滤波状态继续保留。
- 使用实际控制周期，内部拆分为不超过 1 ms 的积分步长。非正、非有限或超过 100 ms 的周期不推进滤波状态。
  内部子步不会提高硬件命令下发频率。
- 退出 MOVEJ 或被其他运动抢占后，下次 servo 初始化会重新建立状态。
  定时单段、多路点轨迹不能选择 servo；HOME 也不能使用 servo。
- 保留原算法的离散切换律和梯形积分：速度、加速度可能有离散超限，到位附近可能有微小抖动，
  不能视为严格运动约束保证。无效或超限目标直接拒绝，保留原目标。每个积分子步裁剪输出到位置限位，
  触限时清零该关节滤波速度和加速度；这是位置截断，不保证触限时导数连续，也不保证实机关节无超调。
  此模式不增加遥操作消息超时机制；停止发送后会继续追踪最后目标。

## Action 时间输入（新版消息，不兼容旧生成代码）

JointTrajectory Goal 使用整条任务的 `time_mode` 和 `movej_trajectory_duration`（秒，0 表示未指定），
JointWaypoint 使用 `builtin_interfaces/Duration time_from_start` 累计到达时间，
不再有逐点 time_mode/movej_trajectory_duration。Result/Feedback 不变。

时间模式需显式设置 `time_mode: true`（ROS bool 默认 false）：

- 正 movej_trajectory_duration + 各点时间全零：按路径长度分配总时长，并在任务实际开始规划时
  更新 ROS 参数 movej_trajectory_duration；新值持续影响后续默认时间任务。
- movej_trajectory_duration=0 + 各点非负且非递减的累计时间：相邻时间相减得到段时长，不更新参数。
- movej_trajectory_duration=0 + 全零路点时间：使用当前 movej_trajectory_duration 分配。
- 总时间和逐点时间同时提供、累计时间倒序或非法 Duration：拒绝。

所有插值器接收同一组移动段时长。只给总时长/约束时合并相邻重复位置后规划；
逐点累计时间允许相等，但零时间只能对应零位移并被跳过；零时间有位移拒绝。
逐点时间中的正时间零位移表示停留，按指定时长保持。DOUBLES 在停留边界停车，
不跨停留转接；运动块内部继续使用原有 blending。全部段被跳过时立即成功，
planned_duration=actual_duration=0，不启动运动。DOUBLES 移动段必须长于一个控制周期。
首点是目标；若首点 t=0，仅当其与真实当前位置相同时跳过。
约束模式 `time_mode: false` 仅支持 DOUBLES，所有时间字段须为零；
linear/tanh 明确拒绝约束模式，时间模式也不新增 max_* 约束保证。
DOUBLES 非零 blending 可能改变实际轨迹时间及经过中间点的行为，查看 planned_duration。

Goal 拒绝、执行前取消或被替换不更新参数。延后 Goal 在实际应用时才更新；
更新成功但随后规划失败时，参数仍保留新值，无事务回滚。正在执行的轨迹使用
已生成的时间快照，后续外部参数更新不重新定时。持久设置失败会返回失败结果。

旧客户端每段 [2,3] 秒应迁移为累计 [2,5] 秒，不可只重命名字段。
旧 JointTrajectory Service 类型、生成配置和公共实现已删除。
需要重建消息包及所有依赖消费者并重启，禁止混用新旧类型生成代码。
本次只改 Action，Topic 现有时间机制保持原样。

例如原生 Goal（两个关节、两个目标，2 秒和 5 秒到达）：

```yaml
joint_names: [joint1, joint2]
time_mode: true
movej_trajectory_duration: 0.0
waypoints:
  - position: [0.1, 0.2]
    time_from_start: {sec: 2, nanosec: 0}
  - position: [0.3, 0.4]
    time_from_start: {sec: 5, nanosec: 0}
```

若只要整条轨迹共 5 秒，改为 movej_trajectory_duration: 5.0，且两个路点 time_from_start 都留零。
Python 接口及其示例需要另行迁移后才能使用本版消息。

### Action 路点转接默认值

`JointTrajectory.Goal.use_waypoint_blend_ratio=false`（默认）时，在实际开始规划时读取控制器
`movej_trajectory_blend_ratio`，作为本次轨迹的默认值。为 `true` 时使用各路点的
`blend_ratio_percent`（范围 `[0, 1]`），其中 `0` 显式关闭转接。
逐点覆盖不修改 ROS 参数；该规则与总时长/逐点累计时间选择无关。
只有 DOUBLES 使用转接比例，linear/tanh 不使用；停留边界不转接。
旧客户端若需保留显式比例（包括零），必须在 Goal 上设置新布尔字段为 `true`。
消息定义发生变化，需重建消息包、公共库及相关控制器/客户端，并重启并重新 source 工作空间。

## COMPLIANCE 力位混合控制与调参

[控制器实现](src/FSM/StateCompliance.cpp) · [伺服限制计算](include/arms_controller_common/FSM/PositionServoGuard.h) · [路径规划](src/FSM/CompliancePath.cpp) · [操作、接口与日志](../../controller/ocs2_arm_controller/COMPLIANCE.md)

### 设置和确认参数

分体模式修改 `ocs2_arm_controller.ros__parameters`，全身模式修改
`ocs2_wbc_controller.ros__parameters`。配置位于机器人描述包的
`config/ros2_control/compliance.yaml`。W2 文件包含两段，M6 CCS 文件只有分体段。
未配置的值见 [StateCompliance.h](include/arms_controller_common/FSM/StateCompliance.h)。
启动文件、面板和在线设置都可能影响节点当前值。下面以分体控制器为例，先在仿真中逐项验证。

```bash
node=/ocs2_arm_controller
ros2 param get "$node" compliance_task_selection_left
ros2 param get "$node" compliance_task_selection_right
ros2 param get "$node" compliance_force_setpoint_left
ros2 param get "$node" compliance_force_setpoint_right
ros2 param get "$node" compliance_hybrid_force_damping
ros2 param set "$node" compliance_hybrid_force_ki 0.0
ros2 param get "$node" compliance_hybrid_force_ki
```

最后两行关闭新增积分并回读，已有积分可能仍在衰减。记录修改前的值，试验后恢复。
在线修改只影响当前节点，持久化需更新对应 YAML 并重新加载控制器。
下文参数均省略 `compliance_` 前缀。六维顺序为 `[Fx,Fy,Fz,Mx,My,Mz]`，
平移和旋转分别使用 m、rad，力和力矩使用 N、N·m。

### 从测量到关节指令

1. 进入状态先清理旧状态，再以上次关节指令的正运动学结果初始化目标。
   FT 先扣除工具重力，再用静止采样估计残余零偏。去偏后将力旋转到基座系，
   将力矩参考点从传感器原点移到末端原点。核对负载、`gravity_frame`、
   `gravity_accel` 和 `force_feedback_sign`，避免把重力残差当接触力。
2. 左右臂各自用 `task_selection_left/right`：取 0 跟踪位姿，取 1 跟踪该侧
   `force_setpoint_left/right`。例如左臂仅 Z 力控用 `[0.0,0.0,1.0,0.0,0.0,0.0]`。
   力控轴不跟踪该方向路径位置；目标为零仍是力控。每轴设定值校验上限为
   20 N、5 N·m，实际接触峰值可能更高。某一侧无有效 FT 时，该侧力控轴不计算、
   速度置 0（保持不动），不影响另一侧。切回位控时就地重设目标，避免追赶旧目标。
3. 位控使用实测位姿闭环，旋转误差用 AngleAxis 表示。位置反馈、积分和路径前馈
   合成速度，平移与旋转各组同步加减速。力控按接触状态生成速度，经过阻尼、
   限速、滤波和行程限制后，逐轴限制指令领先量，再进行逆解。
4. 逆解得到关节速度，积分为位置指令。守卫按最终指令的 FK 增量更新虚拟行程。
   关节空间兜底缩放由腰和双臂共用，无有效反馈的轴跳过该项检查，以免冻结另一臂。
   已建立力反馈后，在选有力控轴时反馈丢失会按实测位置转 HOLD，撤销剩余推进指令。

### 先判断哪个参数在起作用

默认启用 `servo_guard_enable`。令 T 为 `servo_delay` 加两路低通延迟。
每路按 500 Hz 基准计算 `-0.002 / ln(1-alpha)` 秒，alpha 为 1 时延迟为零。
实际低通系数随控制周期换算。令 B 为 `servo_bandwidth_hz`，r 为
`servo_bandwidth_ratio`（最大 0.25）。每轴的关键限制如下。

```text
rate = min(2π B r, 0.5 / T)
K_eff = min(hybrid_pos_stiffness / (1 + hybrid_pos_damping), rate)
D_eff = max(hybrid_force_damping, servo_stiffness_bound / rate)
horizon = T + 1 / (2π B)
接近速度上限 = min(hybrid_force_vmax, servo_max_lead / horizon)
```

以下为仓库 YAML 加头文件默认值的平移轴算例，假设无其他覆盖。两路 alpha 均为
0.15，延迟配置 0.04 s，T 约 0.0646 s。数值为限幅计算结果，未计入逆解和硬件跟踪误差。

| 配置 | B / r | K 配置 → 生效 (1/s) | 刚度上界 (N/m) | D 配置 → 生效 (N·s/m) | 接近设置 (m/s) |
|---|---|---|---|---|---|
| W2 分体 | 3 / 0.25 | 15 → 4.71 | 1000 | 300 → 300 | 0.03 |
| W2 全身 | 5 / 0.25 | 15 → 7.74 | 1000 | 300 → 300 | 0.03 |
| M6 CCS 分体 | 3 / 0.20 | 15 → 3.77 | 50000 | 8000 → 13263 | 0.002 |

所以 W2 分体把 K 从 15 调到 10 仍会得到 4.71。M6 CCS 单独减小 D 也可能没有变化。
W2 分体的 horizon 约 0.118 s，0.0045 m 领先量允许约 0.038 m/s，随后受
0.03 m/s 力控限速约束。带宽和刚度上界应来自实际执行器和接触对象的辨识。
W2 的软接触配置不能直接套到硬表面。关闭守卫会同时影响领先量和积分保护。

### 按现象调整

先检查双侧 FT 时间戳、空载零偏和坐标方向，再固定路径、姿态和接触材料。
一次只改一项，记录首触峰值、稳定时间、稳态误差、路径横向偏差及限幅状态。

| 现象 | 参数与实际效果 |
|---|---|
| 校准不稳定 | 增大 `zero_cal_duration` 延长窗口，`zero_cal_settle` 占用窗口开头，降低 `zero_cal_still_vel` 使采样更严格。增大 `ft_timeout_sec` 会延后丢帧判定。 |
| 首触峰值高 | 先降低 `hybrid_force_approach_vel`。`hybrid_force_vmax` 同时限制退让，过低会拖慢卸力。 |
| 小目标反复接触 | 对照 `hybrid_force_contact_eps` 和死区。W2 在幅值超过 1.5 时进入接触，回到 0.9 或以下就退出。0.5 N 目标可能再次触发匀速推进。阈值是六轴共享标量，力矩轴也使用相同数值。 |
| 接触后响应慢 | 检查 D_eff。近似线性接触、忽略积分和延迟时，时间常数约 D_eff/k。k=285 N/m 时，D=300 约 1.05 s，D=10611 约 37 s。 |
| 持续拖拽或过冲 | 减小 `hybrid_force_ki` 或 `hybrid_force_ki_max`，增大 `hybrid_force_ki_leak` 加快遗忘。积分等效位移约 I/k，在 285 N/m 下 5 N 对应 17.5 mm，0.5 N 对应 1.75 mm。泄漏过大会留下残差。 |
| 静止漂移或噪声 | 先排查零偏。增大 `hybrid_force_deadband` 会忽略更多小误差。减小 `wrench_lpf_alpha` 更平滑但滞后增大，可能加剧接触振荡。`force_vel_lpf_alpha` 主要平滑加速，减速、停止和反向旁路旧速度。 |
| 位控跟不上 | 核对 K_eff、`hybrid_cart_vmax`、`hybrid_joint_vmax` 和逆解残差。增大 `hybrid_pos_ki` 可消除持续偏差，`hybrid_pos_ki_max` 限制积分贡献。 |
| 手腕过零抖动 | 增大 `hybrid_pos_vel_damping` 或 `hybrid_force_vel_damping`，代价是更大滞后。阻尼用上一拍关节指令速度经 J 映射，低速渐弱。力控阻尼只减速，不反推。 |
| 行程到顶 | 查看 fdisp 指令与实测、stalled、servo_limited。增大 `hybrid_force_xmax_margin_ratio` 提前减速。`hybrid_force_xmax_lin/ang` 限制虚拟行程，实测越界另行转 HOLD。检查不可达方向和约束后再评估行程。 |

### 接触门控和积分

令 e 为目标减去带反馈符号的滤波测量，死区处理为
`f_eff = sign(e) max(|e| - deadband, 0)`。门控比较滤波测量的绝对值。
未接触时清积分，接近速度为正且目标幅值超过死区时沿目标方向匀速接近，
其他情况用 `f_eff / D_eff`。进入阈值为 eps，退出阈值为 0.6 eps。eps 为零时直接走导纳。

接触后先按 `max(0, 1 - leak·dt)` 衰减积分，再视响应和限幅状态累加
`ki·dt·f_eff`，限幅后输出 `(f_eff + I) / D_eff`。死区内旧积分仍可能产生速度。
启用守卫时，死区外若积分抵消纠偏方向则清零。可选 `hybrid_force_pos_stiffness`
按实测行程加入回弹，增大能减少不可达时的漂移，也会引入力偏差。

接触会压低瞬时速度。控制器同时比较累计实测与指令行程，避免把正常接触误判为停滞。
指令行程超过上限的 0.5% 后，若实测比例持续不足，触发停滞保护并衰减积分。
先看 D、积分、接触、realized 和限幅状态，再对比 vach（J 乘关节速度）与实测速度，
区分逆解受限和执行器跟踪滞后。

### 曲面贴合、逆解与碰撞

- 贴合只修改目标姿态，旋转三轴应设为位控。每臂的力位轴、贴合指令和偏置遥测
  共用 `compliance_task_frame_left/right`（默认 `base`）。面板角度用度，参数用 rad。
  贴合外环由 `compliance_align_method` 选择两种模式：
  - `force_normal`（默认）：纯力法向姿态跟踪（不积分腕部力矩）：`surface` 用估计法向，其他任务系用
  滤波后的接触合力方向作为参考法向，做全 3D 最短轴对齐（不再限制单轴；
  `compliance_align_curvature_direction` 仅为兼容保留，已忽略）。步进用**目标姿态**
  误差（转到参考即停，不会因实测滞后/不可达而积分 windup）；完成用**实测姿态**误差。
  - `torque_admittance`：旧版腕部力矩误差导纳积分，失接触按 `compliance_align_release` 回中。
  RViz 面板的「贴合方式」下拉框写 `compliance_align_method`，状态消息回传 `align_method`。
  `surface` 用实测滑动方向去除摩擦分量，法向更新上限 0.8 rad/s。运动中冻结参考
  法向；目标与实测都到位且实测线/角速度足够小后若切向力仍超阈值，参考法向朝时间窗
  平均的力方向做阻尼更新（每轮 25%、单轮 ≤1.15°、累计 ≤3.4°、最多 4 轮），收敛或到
  上限后锁存冻结参考；路径回放期间整个贴合外环冻结，避免 refine 把直线拉弯；
  `compliance_surface_orientation_align_freeze=true` 可在起点对准后永久冻结更新
  （仍叠加已有 bias）；`compliance_surface_orientation_align_during_path=true`
  可让路径回放期间继续更新贴合外环（配合 `task_frame=surface` 持续估计法向，
  保持切线姿态）。非 `surface` 任务系切向力仅触发 refine，锁存后按角度+稳定
  时间判定完成，不再因摩擦切向力超阈永不报 done。
  偏置按 `compliance_surface_orientation_align_max_rate` 限速、按 `align_max` 限幅；
  姿态旋转时用接触力矩估计接触点并在捕获参考时快照冻结（`contact_offset` 可手动
  覆盖）；目标位置按捕获锚点与平滑的目标姿态计算
  $(R_{\text{anchor,target}}-R_{\text{target}})r$ 平移（不用实测姿态，避免噪声/振动
  经杠杆回灌位置目标），使旋转绕接触点而非 TCP。建立锚点同时把内部目标沿力控轴
  重定位到当前实测 TCP，消除“力轴目标偏移 × 任务轴转动”泄漏到位置轴的切向甩动
  （否则 10° 转动可甩出约 20 mm 并摩擦自激）。
  接触丢失时保持偏置，关闭/切换任务系/重进会话时清零。贴合完成判定 = 实测角度 ≤
  `..._deadband` + 切向力 ≤ `..._tangential_force_tol` + 连续满足 `..._hold_time`
  （稳定后阈值有 1.5× 滞回）。
- QP 在求解中处理关节速度和下一拍位置，DLS 事后截断可能改变末端方向。
  `hybrid_joint_limit_margin` 收紧关节范围，M6 CCS 腕部还需核对
  `|q6| + |q7| ≤ wrist_coupling_max`。冗余方向可用于回避限位。
  无约束、单位任务权重下，奇异方向增益约为 σ²/(σ²+λ²)。
  σ=0.1 时 λ 从 0.1 降到 0.02，增益从 0.50 升到 0.96，但关节速度可能增大。
  `hybrid_qp_lambda` 与 `hybrid_dls_lambda` 分别用于对应求解器。
- 避碰在指令构型计算距离和梯度，缓存原始距离并在刷新间隔内预测。
  进入 `collision_activate_distance` 后逐步限制接近速度，到 `collision_safe_distance`
  附近趋于停止。DLS 也可通过 KKT 重解处理碰撞约束。独立停机阈值来自
  `selfCollision.minimumDistance`。提高 `collision_check_hz`、`collision_max_pairs`
  或 `collision_budget_us` 会增加计算开销，预算为零表示不限时。需测量单对耗时，
  旧 M6 CCS 记录中网格单对约 70 ms，简化几何整次约 5 µs，不能由预算推断最坏周期。

### W2 全身模式

`waist_mode` 取 `qp_always` 时腰持续参与，`qp_gated` 按需参与。
条件数超过 `waist_cond_max`、限位余量小于 `waist_gate_joint_margin`、
肩腕距离除以 `arm_max_reach` 超过 `waist_gate_reach_ratio`，任一满足即可触发。
释放要求启用的判据均恢复，阈值分别乘 0.8、1.5、0.95。门控关闭时偏航仍可跟随。
`follow_target` 跟随方位，`manual` 接收绝对偏航角，`off` 保持指令。
偏航跟随时增大 `waist_comfort`、`waist_deadband` 或 `waist_filter_tau` 可减少小幅动作，
增大 `waist_gain` 加快响应，仍受 `waist_rate` 和 `waist_soft_limit` 约束。

腰部参与时固定联合 QP，变量依次为腰、左臂、右臂。`joint_solve_arms` 默认 both。
单侧求解会冻结另一侧关节并停止该侧力调节，腰运动仍会改变其末端位置。
偏航和升降的正则系数分别为 λ 乘 `qp_waist_weight` 和 `qp_waist_lift_weight`。
减小 λ 会同时降低腰部代价。升降速度由 `waist_lift_rate` 限制，
`waist_lift_limit_margin` 收紧位置范围。降低速度上限不一定减少总行程。

`waist_alloc_tau` 平滑分配的腰速。`waist_ff_enable` 开启时用实测腰速补偿末端速度，
先核对 velocity 接口单位。W2 配置 `waist_ff_vel_scale=0.0062112` 约为 1/161，
只适用于对应电机侧读数。关节侧读数不能重复折算。`waist_ff_tau` 增大可减少量化跳变，
`waist_ff_max` 限制补偿幅度。关闭前馈时直接采用联合解，避免重复计算腰的贡献。

### 路径输入与回放

RViz 将每个嵌套矩阵解析为一条路径，裸行和单层数组归入同一组。逐行解析，
普通点为 x y z qx qy qz qw。C 行用 10 个数（via 三维加终点七维），
或 13 个数（前置起点三维，须与上一点重合）。三种格式的位姿起始偏移为 0、3、6。
三点确定圆弧，轴方向保证经过 via，共线退化为直线，整圆至少拆成两段。
面板优先使用可取消的 Action，不可用时回退到话题，接口随 COMPLIANCE 进入和退出创建与销毁。

零圆角时逐段停车，`path_corner_dwell` 增加顶点停留，`path_jerk` 为零用梯形，
正值启用双 S 规划。非零圆角允许连续过渡，切向不连续的圆弧接缝可能退回停车。
开链多圈往返。梯形按时长缩放时速度除以 k，加速度除以 k²，保持三角或梯形区间，
再校验速度上限。回放从当前目标衔接起点（存在平移力控轴时改用当前实测位置，
避免把力控接近积累的力轴目标偏差跑成一段无效入段），入段跳过跟踪滞后检查。
正式回放只统计位控轴，持续落后且实测速度不足才报警，避免正常伺服延迟导致误停。

### 历史调参数据

以下摘自原 W2 配置注释，工况不同，供复测对照。本次文档整理未复现实验。

| 工况 | 原记录 |
|---|---|
| 连续过弯，位置速度阻尼 0.15 → 0.25 | Fz 峰峰值 2.4 → 1.3 N，10 Hz 分量 1.4 → 0.11 N，滞后 2.7 → 3.3 mm |
| 四段直线，QP λ 0.1 → 0.02 | 最大横向偏差 6.8 → 0.95 mm，滞后 6.9 → 3.1 mm，逆解残差 0.041 → 0.004 m/s |
| 930 mm 闭合四边形，偏航权重 10 / 20 / 50 | 腰摆 4.14° / 0.79° / 0.15°，偏差 2.74 / 1.35 / 1.08 mm |
| W2 mock，Z− 100 mm，升降权重 5 / 10 / 15 / 20 / 50 | 到达 99.6 / 98.1 / 95.9 / 93.3 / 80.9 mm，后两组未通过原测试 |
| 升降权重 5，50 mm/s，升降限速 0.03 / 0.04 / 0.05 rad/s | 到达 98.4 / 99.3 / 99.6 mm，峰值 1.88 / 2.38 / 3.16 °/s |
| 六方向 50 mm，腰速前馈开启 | X− 横向峰值从 1.42 降至 0.38 mm。带宽从 3 调到 5 Hz 时 Y− 偏差从 0.67 降至 0.45 mm，6.5 Hz 时回升至 1.04 mm |
