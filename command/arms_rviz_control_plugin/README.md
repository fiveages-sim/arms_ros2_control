# Arms RViz Control Plugin

面向 OCS2 / WBC 机械臂控制的 RViz2 面板与视口 HUD：FSM 切换、关节与末端目标、夹爪、WBC 能力，以及跟踪误差 / 遥操状态叠加层。

在 RViz 中通过 `Panels` → `Add New Panel` 添加面板；HUD 通过 Displays → Add 添加。类名前缀均为 `arms_rviz_control_plugin/`。

| 类名 | 类型 | 用途 |
|---|---|---|
| `OCS2FSMPanel` | Panel | FSM 状态切换；可选 WBC 模式控制 |
| `JointControlPanel` | Panel | MOVEJ 关节目标 / OCS2 末端绝对·相对目标；腰部点动 |
| `GripperControlPanel` | Panel | 夹爪开关与位置百分比 |
| `WbcCapabilityPanel` | Panel | 只读：WBC 能力标志 |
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

绝对模式显示控制器在 `*_current_target.header.frame_id` 坐标系下的目标位姿，可能与 RViz 的 Fixed Frame 或实测末端位姿不同。米制下四元数分量无单位。厘米/角度模式按 ZYX 分解四元数，pitch 为 ±90° 时固定 yaw 为 0，等效旋转保留在 roll 中。

切换单位和发送时只读取修改过的字段。未编辑的位置和姿态保留原始精度，单独修改位置会保留原四元数。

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
