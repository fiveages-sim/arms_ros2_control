# Arms RViz Control Plugin

面向 OCS2 / WBC 机械臂控制的 RViz2 面板与视口 HUD：FSM 切换、关节与末端目标、夹爪、WBC 能力，以及跟踪误差 / 遥操状态叠加层。

在 RViz 中通过 `Panels` → `Add New Panel` 添加面板；HUD 通过 Displays → Add 添加。类名前缀均为 `arms_rviz_control_plugin/`。

| 类名 | 类型 | 用途 |
|---|---|---|
| `OCS2FSMPanel` | Panel | FSM 状态切换；可选 WBC 模式控制 |
| `JointControlPanel` | Panel | MOVEJ 关节目标 / OCS2 末端绝对·相对目标；腰部点动 |
| `GripperControlPanel` | Panel | 夹爪开关与位置百分比 |
| `WbcCapabilityPanel` | Panel | 只读：WBC 能力标志 |
| `ComplianceForcePanel` | Panel | 力/位混合：力控参数、零力校准、轨迹规划（直线 / 圆弧）下发 |
| `TargetErrorDisplay` | Display | 右上：跟踪误差 + MPC（仅 OCS2） |
| `TeleopModeDisplay` | Display | 遥操 HUD：事件总线 + control_input，左上堆叠补位 |

## 目录

- [1. 安装](#1-安装)
- [2. OCS2FSMPanel](#2-ocs2fsmpanel)
  - [2.1 FSM 命令](#21-fsm-命令fsm_commandstd_msgsint32)
  - [2.2 转换规则](#22-转换规则)
  - [2.3 WBC（可选）](#23-wbc可选)
  - [2.4 分体模式（可选）](#24-分体模式可选)
  - [2.5 话题](#25-话题)
- [3. JointControlPanel](#3-jointcontrolpanel)
  - [3.1 分类](#31-分类)
  - [3.2 显示单位](#32-显示单位)
  - [3.3 OCS2 末端位姿](#33-ocs2-末端位姿left--rightcommand3)
  - [3.4 MOVEJ 关节目标](#34-movej-关节目标command4)
  - [3.5 腰部（Body）](#35-腰部body)
  - [3.6 主要话题](#36-主要话题)
- [4. GripperControlPanel](#4-grippercontrolpanel)
- [5. WbcCapabilityPanel](#5-wbccapabilitypanel)
- [6. 使用步骤](#6-使用步骤)
- [7. 说明](#7-说明)
- [8. 实现约定](#8-实现约定)
- [9. ComplianceForcePanel — 轨迹规划标签页](#9-complianceforcepanel--轨迹规划直线--圆弧标签页)

---

## 1. 安装

```bash
cd ~/ros2_ws
colcon build --packages-up-to arms_rviz_control_plugin --symlink-install
source install/setup.bash
```

依赖：`rclcpp`、`rviz_common`、`sensor_msgs`、`geometry_msgs`、`tf2`、`arms_controller_common`、`arms_ros2_control_msgs`（以及对应 Qt）。

---

## 2. OCS2FSMPanel

智能 FSM 切换面板。启动默认 **HOLD**，仅显示当前状态允许的转换按钮。

### 2.1 FSM 命令（`fsm_command`，`std_msgs/Int32`）

| command | 含义 | 典型按钮 |
|---:|---|---|
| 1 | HOME | HOLD → HOME |
| 2 | HOLD | HOME/OCS2/MOVEJ → HOLD |
| 3 | OCS2（MPC） | HOLD → OCS2 |
| 4 | MOVEJ | HOLD → MOVEJ |
| 100 | HOME 下切换 Home↔Rest 姿态 | HOME 下「切换姿态」 |

### 2.2 转换规则

1. **HOME**：可到 HOLD；可多次切换 Home/Rest 姿态（command=100）
2. **HOLD**：可到 OCS2、MOVEJ 或 HOME
3. **OCS2 / MOVEJ**：只能回到 HOLD

按钮按控制器回报的 `fsm_state` 显示，不在面板本地推断状态转换。

### 2.3 WBC（可选）

面板每 500 ms 持续检查 ROS 图中的节点名称（忽略 `spawner_*`），在发现 `ocs2_wbc_controller` 连续两拍稳定出现后自动切换到 WBC 控件与订阅，在其退出后自动切回分体/双臂模式（支持控制器晚启动、重载与退出）。在 OCS2 状态下显示 WBC 控件，布局为：

| 行 | 左列 | 中列 | 右列 |
|---|---|---|---|
| 1 | 左臂开关 | — | 右臂开关 |
| 2 | 双臂耦合开关 | — | 参考关节开关 |
| 3 | 底盘模式 | 身体模式 | 头部模式 |
| 4 | 底盘下拉框 | 身体下拉框 | 头部下拉框 |

第 3/4 行的三列之间有竖直分割线；模式下拉框的当前文本、弹出列表项，以及
“左臂 / 右臂 / 双臂耦合 / 参考关节”标签均居中显示。下拉框没有独立的右侧
箭头按钮，点击框内任意位置即可展开列表。

底盘下拉框有“锁定 / 随动 / 跟随”三项，经 `mode_command` 下发 `BASE_LOCK` / `BASE_UNLOCK` / `BASE_TRACK`。
“跟随”只在控制器报告 `base_tracking_enabled` 时可选；无移动底盘时整个下拉框禁用。
身体模式的 `BODY_TRACKING` 显示为“追踪”，与头部用词一致。

- 任一手臂禁用时，“双臂耦合”显示灰色 OFF 且不可点；耦合开启时左右臂开关锁定为 ON 且不可点。
- 底盘/身体/头部下拉框发出 `mode_command` 后，仍显示控制器已确认的模式，等 `current_state` 回报后才切换。

### 2.4 分体模式（可选）

FSM 面板在分体/双臂模式下按控制器能力显示“双臂耦合”和“参考关节”开关，复用全身面板的开关组件与区域尺寸，向 `mode_command` 发布 `ARMS_COUPLED` / `ARMS_INDEPENDENT` 与 `HOME_JOINT_ON` / `HOME_JOINT_OFF`。底盘、身体、头部和左右臂独立使能等全身专用控件继续隐藏。

分体 OCS2 区域按“分隔线 → 开关行（`双臂耦合` 与 `参考关节` 左右并排、竖线分隔；仅启用一项时隐藏竖线并居中）→ HOLD”从上到下排列，与全身的“模式控件在上、HOLD 在下”一致；隐藏原状态按钮大框。

面板根据全身/分体选择反馈来源，复用 `WbcCapability` 和 `WbcCurrentState`：

- `ocs2_arm_controller/wbc_capabilities`：读取 `has_home_joint_reference` 与 `has_bimanual_coupling`，判断能力。
- `ocs2_arm_controller/current_state`：读取 `home_joint_reference_enabled` 与 `bimanual_state`，显示实际开关状态。

耦合时左臂近期有指令则优先跟随左侧，左侧空闲后右臂也可带动两臂，保持开启时的相对位姿。

两者均采用 reliable + transient-local；分体不使用消息中的其他全身字段。FSM 通过已有 `fsm_state` 同步。未收到反馈或无能力时显示灰色且不可点击；有能力时 ON 为绿色、OFF 为红色；分体控件区域仅在 OCS2 下显示，其他 FSM 状态隐藏。退出再进入 OCS2 后跟随控制器恢复默认值，RViz 晚启动也可收到最新状态。与全身相同，后端仍可在其他活跃 FSM 状态处理 CLI 的 `HOME_JOINT_ON` / `HOME_JOINT_OFF` 命令；在 HOLD 中关闭不代表下次进入 OCS2 仍关闭，进入时会恢复 `activateDefault`。

“参考关节”是关节姿态软回拉开关，不触发 HOME 运动，也不改变电机使能。升级后构建分体控制器和本插件，并重启控制进程与 RViz；不新增自定义消息。

### 2.5 话题

| 方向 | 话题 | 类型 |
|---|---|---|
| 发布 / 订阅 | `fsm_command` | `std_msgs/Int32` |
| 发布 | `mode_command` | `std_msgs/String`（全身及分体） |
| 订阅 | `ocs2_wbc_controller/wbc_capabilities` | `WbcCapability`（全身） |
| 订阅 | `ocs2_wbc_controller/current_state` | `WbcCurrentState`（全身） |
| 订阅 | `ocs2_arm_controller/wbc_capabilities` | `WbcCapability`（分体） |
| 订阅 | `ocs2_arm_controller/current_state` | `WbcCurrentState`（分体） |
| 订阅 | `fsm_state` | `std_msgs/Int32`（transient_local，按控制器实际状态显示按钮） |

所有话题均为相对名，随 RViz 节点 namespace 解析；多机器人时把 RViz 放在对应 namespace。

---

## 3. JointControlPanel

在 **OCS2（command=3）** 或 **MOVEJ（command=4）** 下发送目标；订阅 `fsm_state`（transient_local，按控制器上报的真实状态）与 `/joint_states`，按当前状态与分类显示控件。

### 3.0 启动与刷新

- **控制器发现**：从 ROS 图发现 `*_controller`。集合需稳定 1 s；图中仍有 `spawner_*` 节点时继续等待，最长 8 s。随后读取各控制器的 `joints` 及分类参数，并等这些关节都出现在 `/joint_states` 里，才建立控件。
- **热重建**：每 1 s 检查控制器集合，变化（且非空）时自动重建面板；集合为空时保留现有面板。
- **状态门控**：控件只在 OCS2(3) / MOVEJ(4) 下显示；状态切换时重建对应的发布器。
- **回填**：非控制状态下用 `/joint_states` 回填输入框，最高 10 Hz；控制状态下不覆盖用户输入。
- **关节类型**：普通关节目标依赖 `robot_description` 解析关节类型；平移关节必须有限位，否则状态栏显示对应关节名，并隐藏发送按钮。OCS2 位姿目标不受此限制。
- **右臂目标**：只有存在右臂关节时才订阅 `right_current_target`。
- **线程模型**：RViz 在 Qt 主线程 spin，ROS 回调中的控件更新通过事件队列排队执行。

### 3.1 分类

根据控制器与关节名自动出现：`全部` / `Body` / `Head` / `Left` / `Right` / `Left Hand` / `Right Hand`。  

面板从当前 ROS 图里发现已经运行、名字以 `_controller` 结尾的节点。夹爪控制器由夹爪面板处理。控制器名已经对应单一类别时，它的 `joints` 全部归入该类别：`left_hand_controller` 归左手，`right_hand_controller` 归右手，头控制器归头部，身体控制器归身体。`ocs2_wbc_controller` 和 `ocs2_arm_controller` 使用 `head_joints` / `body_joints` / `left_joints` / `right_joints`；名单之外的关节按名字规则分类：`head` 归头部，`body` / `lift_joint` 归身体，`left` / `right` 前缀归左右臂。  
`ocs2_wbc_controller` 可覆盖 body/head/left/right；单臂无 left/right 前缀时归到 **Left**，对接 `left_target`。

### 3.2 显示单位

| 选项 | 长度 | 角度 |
|---|---|---|
| **米 / 弧度** | m | rad |
| **厘米 / 角度** | cm | deg |

内部与 ROS 消息始终为 **m / rad**；面板只做显示换算。配置键 `DisplayUnit`（兼容旧键 `AngleUnit`）。

### 3.3 OCS2 末端位姿（Left / Right，command=3）

位姿类型：

| 模式 | 含义 | 发送话题 |
|---|---|---|
| **绝对** | 世界/基座系下目标位姿 | `left_target/stamped` / `right_target/stamped`（`PoseStamped`） |
| **相对基座** | 相对基座（或 `current_target` 坐标系）增量 | `…/relative`（`TwistStamped`） |
| **相对末端** | 相对 EE 坐标系增量（需控制器 `left/right_ee_frame`） | 同上 |

**绝对目标的姿态 UI 随显示单位变化：**

| 显示单位 | 绝对姿态输入 | 线上消息 |
|---|---|---|
| 米 / 弧度 | `qx, qy, qz, qw`（四元数） | 直接写入 `PoseStamped.orientation` |
| 厘米 / 角度 | `roll, pitch, yaw`（度） | 经 **OrientZYX**（`Rz·Ry·Rx`，同 ABB / `tf2::setRPY`）转为四元数再发送 |

回填当前目标时：厘米/角度用 **EulerZYX**（`tf2::Matrix3x3::getRPY`）把四元数拆成 RPY。

相对模式 UI 始终为 `x, y, z, roll, pitch, yaw`（单位随显示模式）。勾选「发送后保持输入」则相对发送后不清空数值。

绝对模式会订阅 `left_current_target` / `right_current_target` 回填；相对模式不覆盖用户输入。

### 3.4 MOVEJ 关节目标（command=4）

按分类向对应控制器发布 `Float64MultiArray`，例如：

- `/<controller>/target_joint_position`
- `/ocs2_wbc_controller/target_joint_position/{left\|right\|body\|head}`
- 单臂 MoveJ：`/ocs2_arm_controller/target_joint_position`（无 `/left` 子话题）

滑条和发送顺序沿用控制器 `joints` 里该类别的相对顺序。不在该控制器 `joints` 中的关节不进入面板。数值按 URDF 限位裁剪。

- **头部耦合限位**：`Head` / `全部` 分类下，若控制器 `head_coupling.enabled=true` 且 `movej_interpolation_type` 不是 `SERVO`/`NONE`，则按 `head_coupling.yaw_joint` / `pitch_joint` 动态收紧头部 yaw/pitch 输入范围（pitch 范围随 yaw 变化并自动裁剪）。
- 每次点击发送前重新读取这些参数；参数不可用时退回 URDF 静态限位。

### 3.5 腰部（Body）

**MOVEJ / 非追踪**：Body 分类下仅在 `/<controller>/waist_lifting_enabled=true` 时显示腰部点动（升降/旋转/俯仰，长按连发），发布 `waist_lifting/turning/phi_command` 并订阅 `/<controller>/current_target_joint` 回填；也可发送关节目标。  
**Body 发送按钮**：独立 body 控制器在 OCS2 与 MOVEJ 下都显示；WBC 只在 MOVEJ 下显示。

**OCS2 + BODY_TRACKING（全身跟随）**：与手臂同构的笛卡尔位姿 UI（共用「位姿」下拉）：

| 模式 | 行为 | 话题 |
|---|---|---|
| 绝对 | 身体目标位姿 | `body_target/stamped` |
| 相对基座 | 一次 SE(3) 增量 | `body_target/relative`（`frame_id`=base） |
| 相对身体 | 相对 `body_frame` 增量 | `body_target/relative`（`frame_id`=`body_frame`） |

显示条件：`FSM=OCS2` 且 `WbcCurrentState.body_state=BODY_TRACKING(2)`（订阅 `/ocs2_wbc_controller/current_state`）。  
绝对姿态单位约定与手臂相同（米/弧度→四元数；厘米/角度→RPY / OrientZYX）。回填订阅 `body_current_target`。  
此时隐藏 Body 关节行与腰部点动，避免与笛卡尔跟踪冲突。

### 3.6 主要话题

| 方向 | 话题 | 类型 | 场景 |
|---|---|---|---|
| 订阅 | `fsm_state` | `Int32` | 显隐与模式 |
| 订阅 | `/ocs2_wbc_controller/current_state` | `WbcCurrentState` | Body TRACKING 门控 |
| 订阅 | `/joint_states` | `JointState` | 关节初值 |
| 订阅 | `robot_description` | `String` | 关节类型 / 限位 |
| 订阅 | `left_current_target` / `right_current_target` | `PoseStamped` | 手臂绝对回填 |
| 订阅 | `body_current_target` | `PoseStamped` | 身体绝对回填（TRACKING） |
| 发布 | `left_target/stamped` / `right_target/stamped` | `PoseStamped` | OCS2 手臂绝对 |
| 发布 | `left_target/relative` / `right_target/relative` | `TwistStamped` | OCS2 手臂相对 |
| 发布 | `body_target/stamped` | `PoseStamped` | OCS2 身体绝对（TRACKING） |
| 发布 | `body_target/relative` | `TwistStamped` | OCS2 身体相对（TRACKING） |
| 发布 | `/<controller>/target_joint_position[…]` | `Float64MultiArray` | MOVEJ / 其它分类 |
| 发布 | 腰部 lifting / turning | `Float64` | Body 点动（非 TRACKING） |

---

## 4. GripperControlPanel

从当前 ROS 图中持续发现夹爪控制器（忽略 `spawner_*`）：名字包含 `gripper`，或名为 `hand_controller`、`left_hand_controller`、`right_hand_controller`。集合变化或全部退出经连续两拍（500 ms 周期）确认后自动更新界面。提供开关与位置（0~1）发送。

| 方向 | 话题 | 类型 |
|---|---|---|
| 发布 / 订阅 | `/<controller>/target_command` | `Int32`（开合同步） |
| 发布 | `/<controller>/target_percent` | `Float64`（0~1） |

- **排列与状态映射**：优先将首条含 `left` 的控制器置于首行、首条含 `right` 的置于次行（若无 `left` 则以首个其它名称控制器作为主左行），其余控制器按名称顺序追加；每个控制器各自维护独立的开合状态。
- **按钮名称**：由控制器名去掉 `_controller` / `_gripper` / `_hand` 等后缀、下划线转空格、首字母大写得到。
- **状态同步与持久化**：通过订阅同一 `target_command` 话题同步，本面板发布后立即更新显示；左右主控制器的开合状态持久化到 `left_gripper_open` / `right_gripper_open`。

---

## 5. WbcCapabilityPanel

只读显示 WBC 能力（移动底盘、身体相对约束、腰锁、自定义关节锁、双臂耦合、身体跟踪等）。

- 订阅：`/ocs2_wbc_controller/wbc_capabilities`（`WbcCapability`，transient_local）

---

## 6. 使用步骤

1. 启动带 OCS2/WBC 的机器人 bringup 与 RViz2。
2. 添加需要的 Panel（至少 `OCS2FSMPanel`；末端/关节调试再加 `JointControlPanel`）。
3. 用 FSM 面板进入 **OCS2** 或 **MOVEJ**。
4. 在关节面板选择分类与显示单位，编辑目标后点击发送。

可选：`ros2 launch arms_rviz_control_plugin test_panel.launch.py`（包内测试 launch）。

---

## 7. 说明

- Joint 面板的绝对目标在 **厘米/角度** 下使用 ZYX 欧拉角（ABB `OrientZYX` / `EulerZYX`）；**米/弧度** 下保持原生四元数输入。
- 相对增量的角速度分量约定为 RPY（与控制器 `PoseBasedReferenceManager` 一致：`dq = Rz·Ry·Rx`）。
- Body TRACKING 笛卡尔目标与腰部 Float64 点动分离：追踪时用 `body_target/*`，点动仅用于 MOVEJ / 非追踪场景。
- FSM 切换走 `fsm_command`；手柄/键盘速度与夹爪仍走 `control_input`（`Inputs`）。

### 三维视窗中的目标跟踪误差 HUD

`arms_rviz_control_plugin/TargetErrorDisplay` 显示在 RViz 网格视图右上角。
Displays → Add → TargetErrorDisplay；`Scale`（0.5–2.0，默认 1.0）调节大小并随配置保存，`Base Link`（默认 `base_footprint`）指定底盘 TF 实测坐标系。

独立订阅相对话题（跟随 RViz 节点 namespace，与控制器发布一致）：
`fsm_state`、left/right/body/head_current_pose 与对应 current_target、`base_current_target`（底盘实测取 RViz TF `Base Link`）、
`ocs2_wbc_controller/current_state`、以及 `mpc_timing`
（`arms_ros2_control_msgs/MpcTiming`：`solve_us` / `period_us`）。
带 namespace 时把 RViz 放在同一 namespace 即可（例如 `ros2 run rviz2 rviz2 --ros-args -r __ns:=/robot`）。没有命令发布器，不影响机器人控制。
以最高 10 Hz 更新显示内容，仅在文字或颜色变化时更新 Ogre 文字元素、实测 1 秒超时，目标保留最后一帧；不同 frame 或无效位姿不计算误差。
全身 WBC 收到 `ocs2_wbc_controller/current_state` 后，只显示已启用的手臂（ARM_ENABLED）、位姿跟踪中的 BODY（BODY_TRACKING，且非 HEAD_FORWARD）、HEAD（HEAD_TRACKING）和 BASE（BASE_TRACKING）。分体、双臂和单臂走 `ocs2_arm_controller`、没有这条状态时，OCS2 期间显示左臂；右臂、身体、头、底盘仅在收到对应 `current_target` 后显示。未启用部分隐藏并收拢空位，切换时清空对应曲线。模式订阅使用 transient-local，支持 RViz 晚于控制器启动。

HUD 顶部固定一张 **MPC** 卡片：大字为最近一次求解耗时（ms），单位 `MPC (ms)`，状态为 `OK` / `OVER PERIOD` / `Waiting for timing`；≤ `period` 为绿色，超过为红色，并叠加最近 5 秒耗时曲线（纵轴上限为 period 的两倍）。超周期不再打终端 WARN，改由此卡片观察跟踪是否会滞后。

位置 ≤5 mm 为绿色、≥20 mm 为红色；姿态 ≤1°为绿色、≥5°为红色，中间黄色。
无效或超时数值灰色，数值显示破折号。颜色阈值调整入口隐藏，Display 配置中仍保存阈值。
使用 RViz 底层 Ogre Overlay 的原生 BorderPanel 与 TextArea 元素，每个末端使用独立细边框、完全透明且无填充的背景、大数字和单位标签，无 QWidget 叠加；文字使用原生 Ogre 元素，趋势线使用小尺寸透明纹理。仅左臂时标题为 ARM，出现右臂后为 LEFT ARM / RIGHT ARM；BODY / HEAD / BASE 分别表示躯干、头部与底盘；POS (mm) / ANG (deg) 分别为位置和姿态误差，BASE 行第二列为平面偏航误差 `YAW (deg)`，位置只计 XY 平面欧氏距离。使用 RViz 自带 Liberation Sans Bold 字体并一次性生成高清字形纹理，不需要额外插件。有效误差仅通过数值颜色表示等级，不显示等级文案；无效数据保留具体原因，未启用跟踪时隐藏整个框。固定标签为黑色粗体。数值不截断。此显示为屏幕叠加，不随 Grid 的相机缩放或旋转。

每个框的位置、姿态数字背后各叠加最近 5 秒的半透明误差曲线，最多 5 Hz 更新。横轴按实际时间滚动；纵轴固定为 0 到对应红色阈值的两倍，红色虚线表示红色阈值，超出上限时在顶部显示短标记。无效数据或采样间隔超过 0.6 秒时断线，RViz Reset 清空历史。不显示时间窗口标注，曲线不另占高度；数字保持不透明并在曲线上层显示，单位沿用下方标签。

HUD 以控制器实际反馈 `fsm_state`（transient-local）为总开关，仅状态 3（OCS2）计算和显示误差与 MPC 耗时。HOME、HOLD、MOVEJ、未知状态或尚未收到状态时隐藏并跳过误差/曲线更新；状态切换清空曲线并等待新的实际位姿。保留目标缓存以兼容仅在目标变化时发布的话题；非 OCS2 模式直接丢弃实际位姿与 `mpc_timing` 回调数据。

### 三维视窗中的遥操状态 HUD

`arms_rviz_control_plugin/TeleopModeDisplay` 是**一个** RViz Display，内部用两个 overlay class 分管显隐（**控制链路仍分离**）：

| Overlay class | 位置 | 显示条件 |
|---|---|---|
| `EventBusTeleopDashboard`（事件总线：VR/外骨骼/脚踏等） | 左上堆叠 | `teleop/mode_state.enabled==true` |
| `ControlInputTeleopDashboard`（control_input：手柄/键盘等） | 左上堆叠 | `teleop_mode.active==true` |

两套都在视口**左上**纵向堆叠；只显示其中一个时自动补到最上。Displays → Add → TeleopModeDisplay；共用 `Scale` 0.5–2.0。未激活或尚未收到对应消息时各自隐藏。不依赖 FSM=OCS2。

**事件总线卡**订：`teleop/mode_state`（`TeleopModeState`，`Reliable` + `TransientLocal`）、`ocs2_wbc_controller/current_state`（腰部跟随）、`teleop/optical_r0_caps`（光学腕/灵巧手会话）。点击可向同 ns 的 `teleop/controller_state` 发修改事件。

单卡内容：标签黑字 + 状态值分色。首行 `TELEOP`+`ON`/`OFF` | `MIRROR`+`ON`/`OFF`；臂列 `L`/`R`+`RUN`/`PAUSE`，摇杆/夹爪同行拆分；中间竖线分隔。摇杆行随路由改写：默认 `STICK XY`/`STICK ZYAW`；`chassis_mode` 时为 `CHASSIS XY` / `CHASSIS YAW`；`BODY_TRACKING` 时双列为腰部 `WAIST XY`/`WAIST ROLL`（`body_stick_plane`）与 `WAIST ZYAW`/`WAIST PYAW`（`body_right_stick_plane`）。`optical_r0_caps≠0`（`vr-xrt wrist`）时隐藏 STICK/GRIP（含 WAIST）；`chassis_mode` 仍保留 `CHASSIS` 行。颜色：TELEOP ON 绿 / OFF 蓝 / MIRROR ON 琥珀 / OFF 灰 / RUN 绿 / PAUSE 红 / TELEOP ON 时 XY 蓝·切面/ZYAW 琥珀，TELEOP OFF 时 STICK/WAIST 灰；CHASSIS 琥珀且不受 TELEOP OFF 影响 / GRIP % 蓝 / GRIP SW 琥珀。不显示拓扑。Latin 文案。多机时 RViz 与 ATM 同 namespace即可。

可点击（左键松开，走事件总线；ATM 侧约束与手柄相同，如 UPDATE 需 FSM=OCS2）：

| 命中 | 事件 | 语义 |
|------|------|------|
| `TELEOP ON/OFF` | `4` | UPDATE ↔ STORAGE |
| `MIRROR ON/OFF` | `7` | 镜像开关 |
| `L RUN/PAUSE` | `3`（必要时先 `16`） | 与左 Y 相同；FULL_BODY 且尚非暂停语义时先发 `16`，等 `mode_state.yb_pause_semantics` 后再发 `3` |
| `R RUN/PAUSE` | `6`（必要时先 `16`） | 与右 B 相同；同上 |

**control_input 卡**另订：`teleop_mode`（`TeleopMode`，`Reliable` + `TransientLocal`）、`control_input`（`Inputs.target` → 当前臂）。只读，不发事件。单卡两行：`ARM`+`L`/`R` 或 `CHASSIS`；`MIRROR`+`ON`/`OFF` | `SPD`+`HIGH`/`LOW`。标签固定黑，L/R/CHASSIS/ON/OFF/HIGH/LOW 按状态变色。手柄与键盘共用此契约。

---

## 8. 实现约定

- RViz 在 Qt 主线程 spin，ROS 回调里的控件更新通过 `QMetaObject::invokeMethod(..., Qt::QueuedConnection)` 排队执行。
- Ogre `TextArea` 在首个渲染帧才确定宽度，HUD 创建后等一帧再刷新一次布局（`refreshLayout`），短标签才能使用最终裁剪区域。
- RViz 自带字体只覆盖拉丁字符，HUD 文案用英文；无效原因会映射为英文（`State timed out` / `Frame mismatch` / `Invalid pose` / `Waiting for poses`）。
- 分体/双臂/单臂（无 `ocs2_wbc_controller/current_state`）时，误差 HUD 只显示已发布 `current_target` 的末端。

## 9. ComplianceForcePanel — 轨迹规划（直线 / 圆弧）标签页

`arms_rviz_control_plugin/ComplianceForcePanel` 的第三个标签页，把多个脚点（含
MoveC 三点圆弧）+ 一个总运行时间打包成一条
`arms_ros2_control_msgs/CompliancePath` 一次性下发。

下发优先走 **Action** `/compliance_send_path`（有进度反馈、可取消）；action
不可用时退回话题 `/<arm>_compliance_path`。两者内容完全一致，规划/校验走同一
条代码路径。

### 9.1 前置条件

1. 控制器处于 **COMPLIANCE**（`/fsm_command` = `5`）。面板的顺序不能反：控制器的
   `StateCompliance::enter()` 会清掉已排队的路径，所以必须**先进 COMPLIANCE 再下发**。
2. `compliance_task_selection` 必须 **全为 0**（纯位置控制）。机型 YAML 默认是
   `[1,0,0,0,0,0]`，第 0 轴是力控（导纳），那一轴不会跟随轨迹。

#### 9.1.1 脚点坐标系 = RViz 的 Fixed Frame

脚点默认**不写死在 `base_link`**，而是启动时取 RViz 当前的 Fixed Frame：

| 启动方式 | Fixed Frame | 来源 |
|---|---|---|
| `split_body.launch.py` | `base_footprint`（或 task 配置的控制系） | `splitbody.rviz:667`，启动时由 `patch_rviz_fixed_frame()` 改写 |
| `full_body.launch.py` | `world`（WBC）或 task 的 `control_base_frame` | `fullbody.rviz:773`，启动时被 `full_body.launch.py:141-157` 改写 |

所以**不管分体还是全身、不管哪个机型，面板里的坐标系和三维视图看到的是同一个系**，
不用手动改。运行中在 RViz 里换 Fixed Frame 也会跟着换；一旦手动编辑过这个输入框，
就不再自动覆盖。

下发时控制器会把 `header.frame_id` 转到 `compliance_teleop_base_frame`（默认
`base_link`）：两者相同时**直接短路、不查 TF**；不同时查 `lookupTransform`，查不到
则**整条路径被拒绝**（`COMPLIANCE path: <side> rejected (第 N 个角点 TF … → base 失败)`）。

### 9.2 界面

| 控件 | 说明 |
|------|------|
| 手臂 / 坐标系 | `左臂`\|`右臂`；坐标系**默认跟随 RViz 的 Fixed Frame**（见 9.1.1），也可手动改写 |
| 脚点输入框 | 多行文本，**一个矩阵 = 一条路径**，格式见 9.2.2；边打字边解析 |
| 组 | 下拉框列出本次输入里的所有路径，切换它只换「看/发」的是哪一组，不改文本；只有一组时置灰。组名取矩阵上方紧邻的注释，没写就叫 `路径 N` |
| 解析结果表 | 只读，8 列：`#`、`X/Y/Z [m]`、`Qx/Qy/Qz/Qw`（4 位小数）—— 就是格式化后的输入数据，与下发内容一一对应。姿态在 RViz 里看（每个点画工具坐标系三轴）；悬停某行可看该点的 RPY |
| 总时长 | 整条折线的总运行时间（含全部圈数，**不含**从当前位姿到起点的入段） |
| 圈数 | `loops`，`duration` 是全部圈数的总时间。**开链折线按往返执行**：2 圈 = 去 + 回，3 圈停在远端 |
| 添加点 | 追加一个点：矩阵排版时插在收尾括号之前并补好逗号，单行矩阵时插在最后一个点后面 |
| 删除选中 | 三种都支持：① **结果表里选中若干行**（Shift/Ctrl 多选）→ 精确删掉这几点对应的 7 个数，矩阵排版和同一行里的其它点都不动；② **输入框里选中几行文字** → 删掉这些整行（含注释、括号）；③ 什么都没选 → 删光标所在行。结果表选中后**直接按 `Delete` / `Backspace` 也一样**（表格只读，Qt 默认不处理这两个键，面板自己接上了） |
| 上移 / 下移 | 作用在**光标所在行**上（不能移动矩阵的收尾括号行） |
| 取当前位姿 | 把当前 TCP 位姿写成 `X Y Z Qx Qy Qz Qw` 替掉光标行（文本为空时追加） |
| 清空 | 清空输入框 |
| 应用设置 | 把 坐标系 / 总时长 / 圈数 写进控制器侧默认值，走 **Service** `/compliance_path_settings`。之后用脚本或其它节点下发时，对应字段留 `0` / 空就会套用这里的值（本面板的「下发」已经把值写进消息里，所以对自己不是必需的） |
| 下发轨迹 | 优先走 **Action** `/compliance_send_path`：goal 受理 → 10 Hz feedback 回放百分比 → result 给结束原因（`done` / `aborted` / `cancelled`），**执行中可按「停止」取消**。action 不可用时（不在 COMPLIANCE）退回话题 `/<arm>_compliance_path`，此时状态行注明「无回执」 |
| 停止（停在原地） | 先 `async_cancel_goal` 取消在飞的轨迹 action，再把当前实测位姿发到 `/left_target`，抢占并取消正在回放的路径，就地保持 |

> 控制器的 Action / Service / 话题都在 `StateCompliance::enter()` 里建、`exit()`
> 里拆。不在 COMPLIANCE 时面板会直接拒绝并说明原因，不会“假装发送成功”。

摘要行实时显示：当前组、脚点数、段数、单趟长度、圈数、总长度、总时长、平均速度；
有解析失败的行时会在末尾标红并给出第一个错误。

### 9.2.1 轨迹点编辑器（直线 / 圆弧）

不用手写文本也能加点：**先选类型，再逐点填**，每行的「取当前点」把机械臂现在的
TCP **位姿**（位置 + 姿态四元数）抄下来。

| 类型 | 三个点里哪些会写进路径 |
|---|---|
| **直线（起点 → 终点）** | 起点、终点，两个都是真实脚点，共用同一个 `姿态` |
| **圆弧 MoveC（起点 → 途径 → 终点）** | 起点、终点写进路径；**途径点只用来定圆**，不是脚点 |

| 控件 | 说明 |
|---|---|
| 类型 | `直线（起点 → 终点）` / `圆弧 MoveC（起点 → 途径 → 终点）`，切换只换下面那两页，不丢已填的数 |
| 起点 / 途径 / 终点 | 每行 `标签 + X/Y/Z + 「取当前点」`。X/Y/Z 单位 m，「取当前点」同时刷新 `姿态` 四个框 |
| 接上一点（仅圆弧起点行） | 起点 = 输入框**最后一个脚点**（位置 + 姿态），圆弧直接接在已有路径后面，中间不会多出一段入口直线 |
| ←选中（仅途径行） | 途径点 = 下方结果表里选中的那一行。想让圆弧穿过路径里已有的某个脚点（把折线改成弧）就用这个 |
| 姿态 | 写进脚点的四元数（`qx qy qz qw`，ROS 顺序），**不参与定圆** —— 几何完全由三个点决定。正常不用手改，`取当前点` / `接上一点` 会自动填，留着它让你核对将要写进去的数 |
| 插入直线 / 插入圆弧 | 按当前类型生成 `起点行 + 终点行` 或 `起点行 + C via 终点行`，追加到当前路径末尾，并回报长度 / 圆心 / 半径 / 扫角 / 转向 |
| 圆弧间不停车 | 勾上后下发 `blend_radius > 0`，控制器改走「整条一条梯形曲线」，相切的圆弧接缝不再停在原地（两段半圆拼整圆可以一口气走完）。接缝切向不连续时控制器会自动退回「每段停到 0」。只对含圆弧的路径生效 |
| 圆角 R | `blend_radius` 的具体数值，`0.05 ~ 50 mm`，默认 `1.0`，只在勾选「圆弧间不停车」时可编辑 |

> **圆角 R 对含圆弧的路径其实只当开关用。** `CompliancePath.cpp` 的圆角几何分支
> 带 `!explicit_arc` 条件（第 306 行），路径里只要有 `C via` 就整段跳过，所以填 1
> 还是填 50 控制器行为完全一样，只是 `>0` 与 `=0` 的区别。
>
> 它真正当半径用是在**纯折线圆角过渡**（没有任何 `kinds=1` 顶点）——那时切点长 =
> `R·tan(θ/2)`，控制器还会按「相邻两角的切点长之和 ≤ 0.9×边长」（`kEdgeUse`）全局
> 等比缩小，所以 R 设太大不会失控，只会被压回去、白吃掉直线段。经验值
> **R ≤ 0.45×最短边长**（两个 90° 角相邻时）。另外 `lat_accel` 现在固定发 `0`
> （不限速）；要走成真圆角，速度受 $v \le \sqrt{a_{lat} R}$ 约束，得同时给 `lat_accel`。

圆弧的几何约定（与控制器 `PathPlan::add_arc3` 同一套算法）：外接圆心 = 中垂线交点；
扫角恒为正、方向编码在 `axis` 里，所以**途径点一定落在起点→终点的这段弧上**，
劣弧还是优弧由途径点落在弦的哪一侧自动决定。三点共线 / 端点重合会被拒绝，想画
整圆请给两段圆弧。

> **总时长不能压得太短。** 控制器按 `总长度 / 时长` 反解速度，超过它的平移速度
> 上限（默认 0.15 m/s）会拒绝执行并在日志里给出最短可行时长，例如：
> `duration 2.00 s 太短：这条路径最短需要 3.51 s（速度上限 150 mm/s，按此时长反解需 263 mm/s）`

### 9.2.2 脚点文本格式（矩阵 = 路径）

**一个矩阵 = 一条路径。** 一条路径写成「外层方括号里套着一行行方括号」，
并列写多个矩阵就是多条路径，用「组」下拉切换下发哪一条：

```
# 接近                      ← 紧邻矩阵上方的注释会成为这一组的名字
[
  [X Y Z Qx Qy Qz Qw],
  [X Y Z Qx Qy Qz Qw]
]

# 扫查一圈
[[0.712401, -0.549088, 0.949855, 0.704416, 0.061629, -0.704416, -0.061629],
 [0.594506, -0.299951, 0.959314, 0.706093, 0.056995, -0.705031, -0.053765],
 [0.667822, -0.138390, 0.965221, 0.706360, 0.054103, -0.705454, -0.049896]]
```

每个点 7 个数：`X Y Z` 位置 [m] + `Qx Qy Qz Qw` 单位四元数。

**分组只看括号套了几层**，所以几种排版都能吃：

| 输入 | 结果 |
|------|------|
| `[[…], […]]` | 1 组 |
| 两个并列矩阵（中间空行/注释都行） | 2 组 |
| 每行一个 `[…]`（单层），或裸的 7 个数 | 1 组（旧的粘贴方式，行为不变） |
| 裸行 + 矩阵混写 | 2 组：裸行是第 1 组，矩阵是第 2 组 |
| 少写一个 `]` | 仍然按"到文本结尾"收尾，能解析 |

**只接受四元数，不接受 RPY 欧拉角。** 欧拉角 → 四元数 → 欧拉角 的往返本身
就带转换误差，而且在 pitch = ±90°（下探姿态）附近有万向锁多解：同一个位姿能
写出无数组 `R P Y`，抄错一个数看不出来。四元数是位姿的唯一表示，写什么就是
什么。

**解析是宽松的**：

- 括号 `[]` `()` `{}` 全部忽略，逗号 / 分号 / 空格 / Tab 都算分隔符
- 行尾多余的 `,` 无所谓，矩阵末尾的尾逗号也无所谓
- **一行里可以放多个点**（该行数量是 **7 的整数倍**就行）
- 四元数自动归一化；长度为 0 的点被剔除
- 6 个数（旧的 RPY 写法）会报错 `第 N 行有 6 个数（应为 7 的整数倍：x y z qx qy qz qw）`

**错误只影响所在的那一组。** 写坏一组的某个点时，该组仍能下发的其它点照常
保留，坏组在下拉框里标 `⚠`（悬停看具体原因）；下发时只校验当前选中的那一组，
别的组写坏了不拦你。

`取当前位姿` 也是按 7 个数写出（6 位小数，位置 µm 级、四元数 1e-6 级），
取出来后可以直接再粘回去，数值不损失。

#### 位置单位固定为 m

X/Y/Z 一律按**米**解析，没有单位下拉、也不做任何自动换算。

唯一的保护是一条量级检查：任何位置分量 `|x| > 20 m` 就判定这一行不是米制
（机器人工作空间 < 2 m），该行被剔除、摘要标红并拒绝下发：

```
← 1 处有问题（第 1 行 X = 712.401 超出 20 m，位置必须是米（若为毫米请先除以 1000））
```

这样既不会因为"猜量级"把手臂送到 712 米外，也不会悄悄乘个 0.001 让人以为单位对了。

解析结果（坐标 + 四元数）显示在下方的只读表里，同一份结果同时驱动
RViz 里的 Marker 和真正下发的 `compliance_path`，三处不会不一致。

摘要行实时显示：脚点数、段数、单趟长度、圈数、总长度、总时长、平均速度。

### 9.2.3 三维视图同步显示
面板会把脚点表实时画到 RViz 三维视图，话题 `/compliance_path_markers`
（`visualization_msgs/MarkerArray`）：

| 元素 | 含义 |
|------|------|
| 球 | 脚点。**起点绿、终点红、中间蓝** |
| 折线 | 相邻脚点之间的直线段 |
| 三轴短线 | 该点的**工具坐标系**（X 红 / Y 绿 / Z 蓝，各 8 cm）—— 球只能看出“走到哪”，姿态对不对得看这三个轴 |
| 橙色数字 | 脚点序号，与表格的 `#` 列一致 |
| 灰色细线 + 灰字 | **其它未选中的路径组**：只画轮廓和组名，方便对照位置；切到哪一组就画哪一组的完整符号 |

任何编辑（增删行、改数值、上移下移、取当前位姿、清空、切手臂、改坐标系）都会
立刻重发；另有 2 s 心跳，保证后加的 Marker 显示也能拿到。

`fullbody.rviz` / `splitbody.rviz` 里已经加了名为 `CompliancePath` 的
MarkerArray 显示，加载即生效。自己配 RViz 时：**Add → By topic →
`/compliance_path_markers` → MarkerArray**。

注意 Marker 用的是表格里的 `坐标系` 字段作 `frame_id`，填了不存在的框架会
导致整个 MarkerArray 被 RViz 丢在 TF 错误里（显示不出来）。

### 9.3 下发的字段

面板固定发：

```
blend_radius = 0 或 界面圆角值   # 0 = 折线模式（每段各自一条梯形曲线，角点停到 0 再转向）
                                 # >0 = 整条一条梯形曲线 + 角点圆弧过渡（角点不停）
speed = 0, accel = 0             # 交给控制器名义值，再由 duration 等比缩放
lat_accel = 0                    # 0 = 不限向心加速度
closed = false
loops = 界面圈数
duration = 界面总时长
kinds[i] = 0/1                   # 1 = 该端点是 MoveC 圆弧终点
via[]                            # 每个 kinds=1 端点一组 x,y,z（只定圆，不是脚点）
```

控制器侧的语义见 `arms_ros2_control_msgs/msg/CompliancePath.msg`：

- `blend_radius = 0` 时**每段独立加减速**，段末速度归零 → 角点停到 0 再转向，
  速度方向不突变，法向加速度恒为 0，没有切角误差。代价是每个中间角点多花 `v/a` 秒。
- `duration > 0` 时按 `v→v/k`、`a→a/k²` 等比缩放命中总时长（梯形形状不变，所以
  时长严格 `k` 倍）。时长拉长 → 加速度按平方下降 → 角点冲过头更小
  （`e ≈ a·τe/K_eff`，辨识值 `τe=38.3 ms`、`K_eff=4.71 1/s`）。

### 9.4 观察

- 规划结果：控制器日志 `COMPLIANCE path: <side> queued — … / 每段停车`（或 `/ 整条梯形`）
- 规划图形：RViz 三维视图里的球/折线/序号（见 9.2.3）
- 进度：Action feedback（面板状态行显示「回放中 42%：3.5 / 8.4 s」，10 Hz）；也可看
  `/left_current_target`、`/right_current_target`（20 Hz）
- 完成：Action result `state=done`，日志 `COMPLIANCE path: <side> done`，之后目标保持在终点
- 中止：Action result `state=aborted`，原因随 `message` 返回，例如
  `跟不上（目标在跑但手臂不动）`（跟踪守卫）、`被同一手臂的新 goal 抢占`
- 取消：Action result `state=cancelled`（面板「停止」按钮）

### 9.5 限制

- **只适合少量真实脚点**：每个中间点都会真的停住，把一段直线/圆弧离散成很多点发过来
  会变成一步一顿。要平滑请用圆弧（`C via`）或勾「圆弧间不停车」。
- 停到 0 会让部分关节**换向**，背隙/摩擦会在角点体现为横向偏差。这一点当前辨识没有
  建模，需要实测确认。
- 停稳后约 3~4 个周期（≈0.4 s）残余振动才衰减完；紧接着反向时会叠在起步上。
- **完全伸直的位姿是运动学奇异点**：如果 home 位姿让手臂沿某个方向满行程展开
  （例如 `y ≈ 0.93 m`），沿该方向径向回退会让期望速度几乎全部落在最弱奇异方向上，
  `vach/v` 接近 0，跟踪守卫会直接判「跟不上」。跑轨迹前先把起始位姿收到屈肘构型。

### 9.6 接口：Service / Action / Topic

三条通道都在 `StateCompliance::enter()` 里创建、`exit()` 里销毁，所以**只在
COMPLIANCE 状态存在**；规划/校验走同一个 `onPathMessage()`，行为一致。

| 通道 | 类型 | 什么时候用 |
|---|---|---|
| `/compliance_path_settings` | **Service** `arms_ros2_control_msgs/srv/SetCompliancePathSettings` | 写一次轨迹默认值（`frame_id` / `speed` / `accel` / `lat_accel` / `duration` / `loops`）。写的是内存，不规划 |
| `/compliance_send_path` | **Action** `arms_ros2_control_msgs/action/ExecuteCompliancePath` | 有始有终的轨迹执行：goal 受理 → 10 Hz feedback（`state` / `elapsed` / `total` / `progress`）→ result（`success` / `state` / `message` / `elapsed`），支持 cancel |
| `/<arm>_compliance_path` | **Topic** `arms_ros2_control_msgs/msg/CompliancePath` | 纯流式：不要回执、不想管 goal 生命周期的调用方 |

**轨迹设置的回退规则**：`CompliancePath` 里 `frame_id` 为空、`speed/accel/lat_accel/
duration` 为 0、`loops` 为 0 时，用设置服务里存的值补上；消息里非 0 就以消息为准
（**消息永远优先**）。不调用设置服务 = 完全旧行为。

```bash
# 轨迹设置
ros2 service call /compliance_path_settings \
  arms_ros2_control_msgs/srv/SetCompliancePathSettings \
  "{arm: 'both', frame_id: 'base_link', duration: 60.0, loops: 2}"

# 轨迹下发（--feedback 才能看到进度）
ros2 action send_goal /compliance_send_path \
  arms_ros2_control_msgs/action/ExecuteCompliancePath \
  "{arm: left, path: {header: {frame_id: 'base_link'},
     points: [x0,y0,z0, qx,qy,qz,qw,  x1,y1,z1, qx,qy,qz,qw]}}" --feedback
```

`ExecuteCompliancePath` 里 goal 只校验 `arm` 合法性；`points/kinds/via` 长度、TF
转换、规划约束的校验放在 `handlePathAccepted` 里做，这样拒绝原因能随 result 一起
返回（`state=rejected`），而不是只丢在日志里。
