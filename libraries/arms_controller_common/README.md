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
| `head_joints` / `body_joints` / `left_joints` / `right_joints` | `[]`（控制器 `auto_declare`） | 仅启动 | 各控制器在构造 MoveJ 之前声明，只处理本控制器的 `joints`。控制器名已经对应单一类别时直接使用：左右手控制器不写入这四份名单，头/身体控制器把本控制器关节写入对应名单。`ocs2_wbc_controller` 和 `ocs2_arm_controller` 保留 yaml 里的名单，没写的按名字规则填入。关节面板从运行中的控制器读取这些参数，launch 不把控制器名单传给 RViz。`StateMoveJ` 只读这些参数；分体控制器不再按关节名重判类别 |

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
