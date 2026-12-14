# Adaptive Gripper Controller

[English](README.md) | 中文

## 1. 概述

自适应夹爪控制器（`adaptive_gripper_controller`）是一个基于 `ros2_control` 框架的夹爪位置控制器。它提供三条独立控制通道（直接位置、开关、百分比），从 `/robot_description` 自动推导关节限位与开合方向，并在闭合运动过程中基于力/力矩反馈与运动停滞检测实现自适应软停，以避免夹爪刚性撞击或过度挤压物体。

---

## 2. 编译

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select adaptive_gripper_controller
```

---

## 3. 配置参数

插件类型：`adaptive_gripper_controller/AdaptiveGripperController`。

`update_rate` 以及 `command_interfaces` / `state_interfaces` 由 `controller_manager` / `ControllerInterface` 在加载时处理（**仅启动**）。本控制器通过单个 `joint`（而不是 `joints` 列表）声明受控关节；未注册 `add_on_set_parameters_callback`，运行期间不会重读参数，修改参数后需卸载并重新加载控制器。

在控制器的 `ros__parameters` 下声明：

| 参数 | 类型 | 默认值 | 边界约束 | 生效时机 | 说明 |
|---|---|---|---|---|---|
| `joint` | string | `"gripper_joint"` | — | 仅启动 | 受控夹爪关节名称 |
| `use_effort_interface` | bool | `true` | — | 仅启动 | 是否请求 `{joint}/effort` 状态接口用于力反馈 |
| `force_threshold` | double | `0.1` | `>= 0.0` | 仅启动 | 软停触发的力/力矩阈值（单位与硬件一致） |
| `force_feedback_ratio` | double | `0.5` | `[0.0, 1.0]` | 仅启动 | 触发软停后向原目标继续推进剩余距离的比例（`0.0`=立即停在当前位置，`1.0`=继续到原始目标） |
| `force_debounce_delay` | double | `0.06` | `>= 0.0` | 仅启动 | 新闭合指令生效后的起步保护窗口（秒），防止起步加速度冲击误触发 |
| `force_sustain_duration` | double | `0.04` | `>= 0.0` | 仅启动 | 有效力与停滞条件需连续满足的最短时长（秒） |
| `stall_velocity_threshold` | double | `0.015` | `<= 0.0` 时禁用 | 仅启动 | 闭合方向速度停滞阈值（`m/s` 或 `rad/s`）；当且仅当速度小于等于该值才判定接触停滞 |
| `require_closing_effort_sign` | bool | `false` | — | 仅启动 | `true` 时仅沿闭合方向产生正投影的力才计数（仿真推荐）；`false` 时取 `abs(effort)`，兼容只上报无符号电流/力幅值的真机驱动 |

### 3.1 配置示例

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100  # Hz
    left_gripper_controller:
      type: adaptive_gripper_controller/AdaptiveGripperController

left_gripper_controller:
  ros__parameters:
    joint: "left_gripper_joint"
    use_effort_interface: true
    force_threshold: 20.0
    force_feedback_ratio: 0.1
    force_debounce_delay: 0.06
    force_sustain_duration: 0.04
    stall_velocity_threshold: 0.015
    require_closing_effort_sign: true
```

---

## 4. 硬件接口

### 4.1 命令接口（必须）

| 接口 | 说明 |
|---|---|
| `{joint}/position` | 关节位置命令输出 |

### 4.2 状态接口

| 接口 | 必须 | 说明 |
|---|---|---|
| `{joint}/position` | 是 | 当前关节位置反馈 |
| `{joint}/effort` | 否（由 `use_effort_interface` 决定） | 当前关节力/力矩反馈；`use_effort_interface: true` 时激活必须存在，否则激活失败 |

---

## 5. 话题接口

所有订阅均使用**相对话题名**（不带前导 `/`），因此会自动遵循节点或 `controller_manager` 所在的 ROS 命名空间，支持多机器人隔离。

若同一控制周期 `update()` 内多个通道同时收到待处理指令，消费顺序及最终优先级为：

```text
{joint}/position_command  <  {controller}/target_command  <  {controller}/target_percent
```

后消费的通道会覆盖先消费的通道（即同时到达时 `target_percent` 最终生效）。在 `/robot_description` 完成限位解析前，所有控制指令都会被忽略并打印告警。

### 5.1 通道 1：直接位置控制

- **话题：** `{joint}/position_command`
- **消息类型：** `std_msgs/Float64`
- **力反馈：** 禁用（纯位置控制，清除软停检测状态）
- **输入处理：** 忽略 `NaN` / `Inf`，并将数值截断到 `[joint_lower_limit, joint_upper_limit]`。

```bash
ros2 topic pub --once /left_gripper_joint/position_command std_msgs/msg/Float64 "data: 0.05"
```

### 5.2 通道 2：开关控制

- **话题：** `{controller}/target_command`
- **消息类型：** `std_msgs/Int32`
- **力反馈：** 闭合（`0`）时启用；张开（`1`）时禁用
- **输入处理：** 仅接受 `0`（移动到 `closed_position`）与 `1`（移动到 `open_position`），其他值直接忽略。

```bash
# 关闭夹爪（启用力反馈）
ros2 topic pub --once /left_gripper_controller/target_command std_msgs/msg/Int32 "data: 0"

# 打开夹爪
ros2 topic pub --once /left_gripper_controller/target_command std_msgs/msg/Int32 "data: 1"
```

### 5.3 通道 3：比例控制

- **话题：** `{controller}/target_percent`
- **消息类型：** `std_msgs/Float64`（`0.0` = `closed_position`，`1.0` = `open_position`）
- **力反馈：** 根据当前位置自动判断方向后决定
- **输入处理：** 忽略 `NaN` / `Inf`，超出 `[0.0, 1.0]` 时自动截断并打印告警。

控制器将百分比线性映射到目标关节角后，结合 `closing_sign`（位置增大是否对应闭合方向）判断本次运动是否向关闭方向移动：
- `(new_target - current_position) * closing_sign > 1e-6`：**闭合方向**，启用软停/力反馈；
- 否则：**张开或静止**，禁用力反馈。

```bash
# 打开至 60%
ros2 topic pub --once /left_gripper_controller/target_percent std_msgs/msg/Float64 "data: 0.6"

# 完全关闭（触发闭合力反馈）
ros2 topic pub --once /left_gripper_controller/target_percent std_msgs/msg/Float64 "data: 0.0"
```

---

## 6. 内部机制详解

### 6.1 跨线程命令收件箱（无锁通信）

在 `ros2_control` 中，话题订阅回调运行在 ROS executor 线程，而控制循环 `update()` 运行在实时（RT）线程。为避免加锁阻塞 RT 线程同时消除数据竞争：
- 订阅回调只负责解析、非法值过滤（如非有限值/越界）和范围钳位，然后将指令写入对应通道的原子收件箱（`memory_order_release`）：
  - `pending_direct_position_`：哨兵 `quiet_NaN` 表示空闲
  - `pending_target_switch_`：哨兵 `-1` 表示空闲
  - `pending_percent_command_`：哨兵 `-1.0` 表示空闲
- 每次 `update()` 开头通过 `atomic::exchange(..., memory_order_acquire)` 原子取走并清空三个收件箱，由 RT 线程**独占**更新 `target_position_`、`direct_position_mode_`、`gripper_target_` 以及软停状态机计时器。

### 6.2 激活与当前位置保持

控制器激活（`on_activate`）时：
1. 重置所有闭合跟踪状态，并清空激活前收件箱中可能残留的旧指令；
2. 从位置状态接口读取当前实测关节位置（非有限值则拒绝激活）；
3. 将 `target_position_` 与 `prev_position_` 初始化为实测当前位置，并立刻下发到位置命令接口。

这样保证控制器在尚未收到用户指令前维持在当前位置，不会使用配置中的默认值（例如 `0.0`）导致夹爪上电/激活瞬间意外运动。

### 6.3 URDF 自动解析与开闭限位判定

控制器以 `KeepLast(1)` + `transient_local` QoS 订阅相对话题 `robot_description`，并在首次收到有效内容时解析（解析完成后置位原子标志 `limits_initialized_`，后续重复发布的描述会被跳过，避免并发修改边界）：

1. **关节限位解析**：在 `<joint name="{joint}"> ... </joint>` 作用域内提取 `<limit lower="..." upper="..."/>`，并通过 `std::minmax` 规范为 `[joint_lower_limit_, joint_upper_limit_]`。
2. **初始位置解析**：依次扫描所有 `<ros2_control> ... </ros2_control>` 块，定位包含目标 `{joint}` 的节，读取 `<state_interface name="position">` 下的 `<param name="initial_value">`。若未提供该参数，则默认按 `0.0` 处理。
3. **开/闭端点推导**：比较 `initial_value` 与上、下限的距离：
   - 距离 `initial_value` **更近的限位**判定为 `closed_position_`；
   - 另一端限位判定为 `open_position_`；
   - 若两侧等距（或 `initial_value == 0` 对称限位），则默认下限为 `closed_position_`、上限为 `open_position_`。

由此自动适配不同机械结构的正反向夹爪（例如“数值变大为张开”或“数值变小为张开”），定义方向符号：

```text
closing_sign = (closed_position_ > open_position_) ? +1.0 : -1.0
```

### 6.4 软停 / 力反馈状态机

单纯使用单帧 `|effort| > force_threshold` 在高刚度夹爪驱动上容易误触发，典型诱因包括：
1. 收到新闭合指令的同一帧中，硬件上报的力矩仍是前一动作（例如刚松开箱体或开爪末段限位）的残留值；
2. 空走闭合刚起步瞬间，位置阶跃引起的加速度冲击会令反馈力短时冲过阈值，但此时夹爪仍在高速向目标收缩；
3. 若只取力矩绝对值，反向阻力或开爪残余力在特定驱动下也可能被误判为夹住物体。

为此，软停状态机在每次非新指令帧且满足前置条件（非直接位置模式、`use_effort_interface: true`、当前处于闭合方向 `gripper_target_ == 0`、尚未触发过软停）时推进检测，必须**同时**满足以下 5 项条件才累积持续时间：

1. **跳过指令到达当帧**：收到新指令的那一次 `update()` 仅重置状态并更新目标，不进行力触发判定；
2. **起步保护窗口已过**：`closing_elapsed_sec_ >= force_debounce_delay_`；
3. **仍有闭合剩余行程**：`remaining_to_target = (target_position_ - current_position) * closing_sign > 1e-4`；
4. **有效闭合力越限**：
   - 当 `require_closing_effort_sign: true`：`effective_effort = current_effort * closing_sign > force_threshold_`（仅闭合方向的力计入，忽略反向力）；
   - 当 `require_closing_effort_sign: false`：`effective_effort = |current_effort| > force_threshold_`（兼容仅输出幅值的真机夹爪）；
5. **运动速度停滞**：若 `stall_velocity_threshold_ > 0`，要求闭合方向差分速度 `closing_vel = (current_position - prev_position_) * closing_sign / dt <= stall_velocity_threshold_`（若配置为 `<= 0` 则关闭速度门控）。

当上述条件连续成立的时间达到 `force_sustain_sec_ >= force_sustain_duration_` 时，状态机锁定本次软停（置位 `force_threshold_triggered_ = true`，避免同一闭合动作内重复触发），并重算保持目标位置：

```text
new_target = current_position + (original_target - current_position) * force_feedback_ratio_
```

- `force_feedback_ratio = 0.0`：在当前接触位置立刻锁死（最小挤压）
- `force_feedback_ratio = 1.0`：保持原始目标（等价于不回退目标）
- `force_feedback_ratio = 0.1 ~ 0.5`：适度往目标内压入一定比例，在稳定夹紧与避免刚性互锁间取得平衡

任意时刻若上述条件之一不成立，持续计时器 `force_sustain_sec_` 清零；若切换到张开方向或直接位置模式，则重置 `closing_elapsed_sec_` 与 `force_sustain_sec_`。

---

## 7. 仿真环境默认软停注入（Isaac Sim / MotrixSim）

为了在未显式调参的机器人资产中开箱即用地抑制仿真夹爪刚性穿模或黏附，`FaSim-Isaac`（`emit_control.py`）与 `fasim-motrix`（`ros2.py`）在生成或加载 `ros2_control` 控制器配置时提供自动默认注入：

- **触发条件**：控制器类型为 `*AdaptiveGripperController`，对应关节在仿真 URDF 的 `<ros2_control>` 中声明了 `<state_interface name="effort"/>`，且配置 YAML **未手动指定** `force_threshold` 或 `force_feedback_ratio`。
- **默认注入参数**：
  - `use_effort_interface: true`
  - `force_threshold: 20.0`
  - `force_feedback_ratio: 0.1`
  - `require_closing_effort_sign: true`
- **环境变量覆盖**：
  - `FASIM_GRIPPER_SOFT_STOP`：设为 `0` / `false` / `no` / `off` 可关闭自动注入（默认 `"1"`）；
  - `FASIM_GRIPPER_FORCE_THRESHOLD`：覆盖默认注入的力阈值（默认 `20.0`）；
  - `FASIM_GRIPPER_FORCE_FEEDBACK_RATIO`：覆盖默认注入的推进比例（默认 `0.1`，自动钳位至 `[0.0, 1.0]`）。

若机器人 YAML 中已经配置了 `force_threshold` 或 `force_feedback_ratio`，仿真启动器会完整保留原配置，不做覆盖。

---

## 8. 话题汇总

以控制器名 `left_gripper_controller`、关节名 `left_gripper_joint`（全局命名空间）为例：

| 话题 | 消息类型 | 方向 | 说明 |
|---|---|---|---|
| `/left_gripper_joint/position_command` | `Float64` | 订阅 | 直接位置控制（无力反馈） |
| `/left_gripper_controller/target_command` | `Int32` | 订阅 | 开关控制（`0`=闭合/启用力反馈，`1`=张开） |
| `/left_gripper_controller/target_percent` | `Float64` | 订阅 | 比例控制（`0.0`~`1.0`，闭合方向自动启用力反馈） |
| `/robot_description` | `String` | 订阅 | 自动解析关节限位与 `initial_value` |

---

## 9. Demo 启动

使用 [demo.launch.py](launch/demo.launch.py) 启动独立夹爪示例：

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch adaptive_gripper_controller demo.launch.py
```

启动参数：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gripper` | `changingtek` | 夹爪描述包前缀（`{gripper}_description`） |
| `type` | `AG2F90-C` | 传递给 `xacro` 的夹爪型号（传空字符串则忽略该参数） |
| `hardware` | `mock_components` | 硬件后端（`mock_components`、`gz`、`isaac` 或 `real`） |
| `use_rviz` | `true` | 是否启动加载 `config/demo.rviz` 的 `rviz2` |

---

## 10. 调试命令

```bash
# 查看控制器状态
ros2 control list_controllers

# 查看硬件接口（确认 effort 状态接口存在）
ros2 control list_hardware_interfaces

# 查看关节位置与力矩反馈
ros2 topic echo /joint_states

# 监控控制器软停触发日志
ros2 topic echo /rosout | grep -E "gripper|Force threshold"
```

---

## 11. 故障排除

| 现象 | 可能原因 | 解决方法 |
|---|---|---|
| 命令被忽略并提示 `Joint limits not initialized yet` | `/robot_description` 未发布、不包含目标关节 `<limit>` 或正在初始化 | 确认描述节点已就绪，核对 `joint` 参数名与 URDF 一致 |
| 空走尚未碰到物体就提前软停 | 起步高刚度脉冲过阈值，或力值方向未过滤 | 保持或增大 `force_debounce_delay`（如 `0.06`~`0.1`）、确认 `stall_velocity_threshold > 0`、`force_sustain_duration > 0`，仿真下开启 `require_closing_effort_sign: true` |
| 力反馈从不触发 | `use_effort_interface: false`、`force_threshold` 过大，或带符号力方向与 `closing_sign` 相反 | 检查 `ros2 control list_hardware_interfaces`；确认硬件 `effort` 符号规则（无符号真机设 `require_closing_effort_sign: false`） |
| 夹爪停在接触瞬间、抓不紧物体 | `force_feedback_ratio` 过小或 `force_threshold` 偏低 | 适当调大 `force_threshold` 或 `force_feedback_ratio`，或改用 `{joint}/position_command` 纯位置控制 |
| 控制器激活报错 `Effort interface was requested but not found` | 配置开启了 `use_effort_interface: true`，但硬件未导出 `{joint}/effort` | 在 URDF `<ros2_control>` 中补齐 effort 状态接口，或显式设置 `use_effort_interface: false` |
| 控制器激活报错找不到位置接口 | `joint` 参数与 URDF/硬件导出名不匹配 | 核对控制器 YAML 中 `joint` 名称 |

---

## 12. 许可证

Apache License 2.0
