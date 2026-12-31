# COMPLIANCE 力位混合控制

[控制逻辑、参数设置和调试效果](../../libraries/arms_controller_common/README.md#compliance-力位混合控制与调参)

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

三条通道内容完全一致，规划/校验走同一个 `onPathMessage()`；**都在 `enter()` 里
创建、`exit()` 里销毁，所以只在 COMPLIANCE 状态存在**。

```
/<side>_compliance_path      arms_ros2_control_msgs/CompliancePath     reliable, depth 1   (Topic)
/compliance_send_path        arms_ros2_control_msgs/action/ExecuteCompliancePath            (Action)
/compliance_path_settings    arms_ros2_control_msgs/srv/SetCompliancePathSettings           (Service)
```

| 通道 | 什么时候用 |
|---|---|
| **Action** `/compliance_send_path` | 推荐。goal 受理 → 10 Hz feedback（`state`/`elapsed`/`total`/`progress`）→ result（`success`/`state`/`message`/`elapsed`），支持 cancel。一条轨迹可能跑几十秒，Service 那种「阻塞等一个 bool」表达不了进度、取消和三种结局 |
| **Topic** `/<side>_compliance_path` | 纯流式：不要回执、不想管 goal 生命周期的调用方。**没有订阅者时消息被静默丢弃**，所以不在 COMPLIANCE 就发了不会有任何报错 |
| **Service** `/compliance_path_settings` | 只写轨迹默认值（`frame_id`/`speed`/`accel`/`lat_accel`/`duration`/`loops`），不规划。写到内存，重启或退出 COMPLIANCE 后仍在（字段在成员里） |

```bash
# 轨迹设置（arm: left / right / both）
ros2 service call /compliance_path_settings \
  arms_ros2_control_msgs/srv/SetCompliancePathSettings \
  "{arm: 'both', frame_id: 'base_link', duration: 60.0, loops: 2}"

# 轨迹下发（--feedback 才看得到进度）
ros2 action send_goal /compliance_send_path \
  arms_ros2_control_msgs/action/ExecuteCompliancePath \
  "{arm: left, path: {header: {frame_id: 'base_link'}, points: [...]}}" --feedback
# Result: success=true state=done "已完成，目标保持在终点" elapsed=5.06
```

**设置的回退规则**：消息里 `header.frame_id` 为空、`speed`/`accel`/`lat_accel`/
`duration` 为 `0`、`loops` 为 `0` 时，用设置服务里存的值补上；消息里非 0 就以
消息为准（**消息永远优先**）。不调用设置服务 = 完全旧行为。

Action 的 goal 只校验 `arm`（`left`/`right`）；`points/kinds/via` 长度、TF 转换、
规划约束的校验在 `handlePathAccepted` 里做 —— 这样拒绝原因能随 result 一起回
（`state=rejected`），而不是只丢在日志里。同一臂只允许一个在飞的 goal，新 goal
会把旧的以 `state=aborted / "被同一手臂的新 goal 抢占"` 收掉。

#### `CompliancePath` 字段

| 字段 | 含义 |
|------|------|
| `header.frame_id` | 角点坐标系（与 `*_target/stamped` 同一套 TF 语义，内部转到 `compliance_teleop_base_frame`）；空 = 用设置值 |
| `points` | 每点 7 个：`x,y,z,qx,qy,qz,qw`（m / 四元数） |
| `kinds` | 可选，与 `points` 的端点一一对应：`0`=直线（默认）、`1`=圆弧。空 = 全直线 |
| `via` | 可选，每个 `KIND_ARC` 端点一组 `x,y,z`（按圆弧出现顺序）—— MoveC 的中间点 |
| `blend_radius` | 圆角半径 [m]，0 = 不圆角（每段独立加减速、角点停到 0）；>0 = 整条一条梯形曲线 + 圆角过渡 |
| `speed` / `accel` | 轨迹速度 / 切向加减速 [m/s, m/s²]，0 = 用设置值（再取控制器默认） |
| `lat_accel` | 圆角向心加速度上限 [m/s²]，实际速度 = `min(speed, √(lat_accel·r))`；0 = 不限 |
| `duration` | 总时长 [s]（含全部 `loops`，不含入段）；>0 时按 `v→v/k`、`a→a/k²` 等比缩放命中该时长，忽略 `speed`/`accel` 的绝对值 |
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

#### 圆弧段（MoveC，`kinds` + `via`）

第 k 个端点标 `kinds[k] = 1` 时，那一段不再是直线，而是**过三点（上一点 →
`via` → 本端点）的真圆弧**：

```
几何：外接圆心 = 三条中垂线交点；扫角恒为正、方向编码在旋转轴里，
      所以 via 一定落在上一点 → 本端点这段弓上；三点共线时自动退化成直线。
前馈：切向 = 圆弧解析切线 × 弧长速度（不是差分、不依赖消息流），
      所以圆弧段的 v_ff 与直线段同等级精度。
```

要点：

- **整圆**需要拆两段：`via` 与端点重合时三点退化成共线，无法定圆。
- **圆弧半径参与 `lat_accel` 限速**：实际速度 = `min(speed, √(lat_accel·R))`，
  `R` 取所有圆弧段的最小半径（与角点圆角共用同一个限速通道）。
- **圆弧与 `blend_radius` 混用**：显式圆弧不再做角点圆角过渡。若连接处切向
  不连续（真尖角），会自动退回「每段停到 0」模式（否则在角点会出现速度方向
  突变，不可执行）；相切连接则保持整条梯形/S 曲线，不停。
- **姿态**：圆弧段按弧长比例 slerp 到端点姿态，`omega_per_meter` 与直线段一致。

RViz 面板（`ComplianceForcePanel` → **轨迹**页）的文本语法：

```
# 直线：7 个数
0.717 0.416 0.819 0 0 0 1
# 圆弧：行首写 C，一共 10 个数 —— via(3) + 终点位姿(7)
C  0.75 0.45 0.82   0.78 0.416 0.82 0 0 0 1
```

#### 文本里怎么表达 MoveC（框里直接敲）

输入框**每一行 = 一个脚点，或者一段圆弧**，靠行首有没有 `C` 和数的个数区分：

| 行 | 个数 | 含义 |
|---|---|---|
| `X Y Z  Qx Qy Qz Qw` | 7 | 从上一脚点**直线**走到这里 |
| `C  viaX viaY viaZ  X Y Z  Qx Qy Qz Qw` | 10 | 从**上一脚点**出发，经过 via，到 X Y Z 的**圆弧** |
| `C  aX aY aZ  viaX viaY viaZ  X Y Z  Qx Qy Qz Qw` | 13 | 同上，但**自带起点** `a`（必须与上一脚点重合，否则报错） |

两种 C 行都是"三点定圆"：平面、圆心、半径、扫角、转向全自动算，**不需要另填任何参数**。
劣弧还是优弧由 via 落在 起点→终点 的哪一侧决定。结果表最后一列会显示算出来的
`圆弧 R=100.0 45.0°`，摘要行会给出圆弧段数和弧长（按真弧长算，不是弦长）。

为什么要有 13 个数那种写法：脚本/别的工具给的 MoveC 都是「起点 : 途径点 : 终点」三组坐标，
原样抄进来就行，不用自己删掉前 3 个数。

一线 + 45° 弧 + 一线（R=100 mm）：注意 C 行的弧起点就是**紧挨着的上一行** `0.6600`，
`0.6000` 那行只是入段直线。

```text
0.6000 -0.5000 0.9585   0.707107 0 0.707107 0        # 入段直线起点
0.6600 -0.5000 0.9585   0.707107 0 0.707107 0        # 圆弧起点
C 0.6982683 -0.4923880 0.9585   0.7307107 -0.4707107 0.9585   0.707107 0 0.707107 0
0.8014214 -0.4000000 0.9585   0.707107 0 0.707107 0  # 出段直线终点
```

同一段弧也可以用 13 个数写成一行（自带起点，多写的 `0.6600 -0.5000 0.9585` 必须
与上一脚点重合）：

```text
C 0.6600 -0.5000 0.9585   0.6982683 -0.4923880 0.9585   0.7307107 -0.4707107 0.9585   0.707107 0 0.707107 0
```

常见错误：

| 写法 | 结果 |
|---|---|
| C 行只有 7 / 12 / 16 个数 | 报错，提示应为 10 或 13 的整数倍 |
| 13 个数但起点 ≠ 上一脚点 | 报错并给出相差多少 mm（避免凭空多出一条直线） |
| 13 个数写在第一行 | 报错：前面没有脚点可接 |
| 第 1 个脚点是 C 行（10 个数） | 报错：路径起点前面没有段可连 |
| 三点共线 | 不建弧，退化成直线（结果表显示"直线（圆弧退化）"） |
| 一段弧想画整圆 | 做不到，请拆成两段（例如两个半圆） |

「画弧」区的那几个按钮就是往框里写这些行，不想手敲就用它们。

##### 面板里直接画圆弧（MoveC 三点）

轨迹页（面板顶部四个标签：**力控 / 辨识 / 负载 / 轨迹**）的「轨迹点」区就是
MoveC 接口本身：**类型选「圆弧」，给 3 个点，出一段圆弧**。不用选平面、
不用填圆心/半径/角度 —— 平面、圆心、半径、扫角、转向全部由三点唯一确定。

| 输入 | 含义 |
|---|---|
| **起点** (x,y,z) | 圆弧的起点 —— **会写进路径**，是一个真实脚点（上一点直线走到它） |
| **途径** (x,y,z) | 圆弧上的一个中间点 —— **只用来定圆，不写进路径**，不是脚点 |
| **终点** (x,y,z) | 圆弧的终点 —— **也会写进路径** |
| 姿态 (qx,qy,qz,qw) | 只决定写进路径的两个脚点朝哪个方向，**不参与定圆** |

每行的 `取当前点` 把机械臂现在的 TCP **位置 + 姿态**一起抄下来；圆弧起点行另外
有 `接上一点`（起点 = 输入框最后一个脚点，圆弧直接接在已有路径后面）、途径行有
`←选中`（途径点 = 结果表里选中的那一行，用来把已有折线改道成弧）。

姿态用**四元数**而不是 RPY：四元数与旋转一一对应（严格说是 q 与 −q 二对一，
二者表示同一旋转），没有万向锁、也不存在 RPY 那种多解；平移到文本里就是输入框
同一种 7 数格式，抄写不丢精度。面板读入时统一归一到 `w ≥ 0` 的分支，所以同一个
姿态永远显示同一组数。四个数正常不用手改 —— `取当前点` / `接上一点` 会自动填。

| 四元数 | 合法性 |
|---|---|
| 四个数全 0 | 不表示任何旋转 → 拒绝，按单位姿态 `(0,0,0,1)` 生成并提醒 |
| 长度 ≠ 1 | 插入前按比例归一化，并在提示里报告原长度 |
| q 与 −q | 同一个旋转，统一取 `w ≥ 0` 那一组 |

生成的两行：

```
<起点 x y z  quat>              ← 普通脚点，7 个数
C  <途径 x y z>  <终点 x y z>  quat   ← 圆弧段：经过途径、到终点，10 个数
```

`C` 行与 `CompliancePath.msg` 的 `kinds[k]=1 + via` 完全对应，控制器直接调
`PathPlan::add_arc3`，所以面板画出来的就是控制器会走的那条弧。

##### 三个空间点能唯一确定轨迹吗？

**能 —— 前提是三点不共线。** 具体说唯一的是这四样：外接圆（圆心 + 半径）、
圆所在的平面、以及"经过途径点、从起点到终点"的那段弧（含扫角与转向）。

自检（`tools/movec_selftest.cpp` 第 9 节，直接编译控制器那份 `CompliancePath.cpp`）：

| 性质 | 测法 | 结果 |
|---|---|---|
| 确定性 | 同一组三点算 5 次，逐点比对采样位置 | 逐位一致（dev = 0） |
| 首尾颠倒 | (a,v,c) vs (c,v,a) | 同一圆心 / 半径 / 扫角（只是反向走） |
| 刚体变换不变 | 三点施加任意旋转 + 平移 | 半径、扫角不变；采样点逐一对应（<1e-12） |
| 退化 | 三点共线 / 起点=途径点 | 不建弧，退化成直线（数学上没有外接圆） |

**但"唯一"不等于"数值可信"**：三点越接近共线，半径按 **1/弧高** 发散 ——

| 途径点离弦高度 h（弦长 200 mm） | 半径 R | 弧高 |
|---|---|---|
| 10 mm | 0.51 m | 10 mm |
| 1 mm | 5.0 m | 1 mm |
| 0.1 mm | 50 m | 0.1 mm |
| 0.01 mm | 500 m | 0.01 mm |

几何上每种情况都唯一，但 h < 0.1 mm 时这条"弧"和直线的差别已经小于一个丝。面板在
**劣弧弧高 < 0.2 mm** 时会插入成功但给橙色提醒：

```
⚠ 三点几乎共线（弧高仅 0.100 mm，R=50.0 m）：这段弧实际≈直线。
  想画明显的弧请把途径点移离弦线。
```

另外，脚本/面板用的 Python 镜像与控制器 C++ 实现在 40 组随机三点上对比：半径相对
误差 2.2e-16、扫角绝对误差 8.9e-16 rad、圆心完全一致 —— 所以长度估算、圆弧径向
偏差分析用的几何与机器人真正执行的是同一条。

三个点怎么定这段弧（与控制器同一套）：

- 外接圆心 = 三条中垂线交点；扫角恒为正、方向编码在旋转轴里；
- **途径点落在起点→终点的哪一侧，就决定走劣弧还是优弧** —— 同一个起点/终点，
  途径点放到另一边就能走 330° 的大弧；
- 三点共线 → 定不出圆，面板直接拒绝并提示；
- 起点 = 终点 → 一段圆弧表达不了 360°，面板也会拒绝（**整圆请给两段**：
  起点→对径点、对径点→起点，再勾上「圆弧间不停车」就能一口气走完）。

快捷按钮（一共 2 个，外加每行都有 `取当前点`）：

| 按钮 | 作用 |
|---|---|
| `取当前点`（每行都有） | 把机械臂现在的 TCP **位置 + 姿态**一起抄下来：X/Y/Z 进这一行，姿态四元数进「姿态」四个框。所以「取当前点 → 改终点坐标 → 插入」就是一条保持当前姿态的直线/圆弧 |
| `接上一点`（圆弧起点行） | 起点 = 输入框**最后一个脚点**（位置 + 姿态），圆弧直接接在那条路径后面，没有多余入口直线。想从机械臂现在的位置起弧就用同一行的 `取当前点` |
| `←选中`（途径行） | 途径点 = 下方结果表里选中的那一行。想把**已有的脚点**当成途径点（让弧穿过它）就用这个 |

起点/终点**没有** `←选中`：这两个本来就是“当前 TCP / 上一脚点”，从结果表里随便
挑一行当弧的端点，等于让手臂先走一段回头路，实际用不上。姿态四个框也不需要手抄
—— `取当前点` / `接上一点` 都会自动填，留着它是为了让你核对将要写进去的四元数。

插入后状态栏会回报算出来的量，便于核对再下发：

```
已插入 MoveC 圆弧：R=100.0 mm，扫角 90.0°，圆心 (0.700, 0.300, 0.950) m；
起点 (0.800, 0.300, 0.950) → 终点 (0.700, 0.400, 0.950) m
```

##### 多条轨迹怎么拼接

规则只有两条：

- **同一个矩阵里按顺序排列 = 一条连续轨迹**。普通行是直线段，`C` 行是圆弧段，
  段与段首尾自动相接（上一段的终点就是下一段的起点）。想接多段就在末尾继续写。
- **并列写多个矩阵 = 多条独立路径**，只能用「组」下拉切换查看/下发，**不会自动串
  成一条**。要连成一条，就把它们的内容并进同一个矩阵里。

停车行为：

- `blend_radius = 0`（默认）→ 每个中间脚点都减速到 0 再转向；
- 勾「圆弧间不停车」且接缝**相切**（例如两段半圆拼整圆、直线与圆弧相切）→ 不停车，
  一口气走完；
- 接缝切向不连续（真尖角）时控制器会自动退回「每段停到 0」，不会出现速度突变；
- 不停车模式下开链路径**不支持多圈**（会瞬移回起点），面板会拦住并提示把圈数设为 1。

> **`blend_radius` 的数值对含圆弧的路径不起作用。** `CompliancePath.cpp` 的圆角
> 几何分支是 `if (limits.blend_radius > 0.0 && !explicit_arc)`（第 306 行）——
> 路径里只要有 `kinds[k]=1`，整段跳过，所以 `1 mm` 和 `50 mm` 行为完全一样，只是
> `>0` 与 `=0` 的区别（`stop_at_waypoints_ = !(blend_radius > 0)`）。
>
> 它真正当半径用只在**纯折线圆角过渡**（没有任何 `C` 行）时：切点长 =
> `R·tan(θ/2)`，控制器再按「相邻两角的切点长之和 ≤ 0.9×边长」（`kEdgeUse`，见
> `CompliancePath.h:85`）全局等比缩小。所以 R 设太大不会失控，只会被压回去、白
> 吃掉直线段；经验值 **R ≤ 0.45×最短边长**（两个 90° 角相邻时）。转角 > 170° 的
> 角直接跳过不圆化。`lat_accel` 同时限速 `v ≤ √(a_lat·R)`（0 = 不限），要走成真
> 圆角得一起给。

预览（`/compliance_path_markers`）会：

- 按**真实曲率采样**画出圆弧（不是两点直连的折线）；
- 用颜色标曲率（蓝 = 直线，红 = R ≤ 50 mm）；
- 在每段圆弧中点标 `R xx.x mm`；
- 沿路径放走向箭头。

##### 怎么验证 MoveC

**第零步：RViz 上应该自动出现**

控制器在 `plan.build()` 成功后**自动**把轨迹发到 `/compliance_path_markers`
（`StateCompliance::publishPathPreview`）：按 `PathPlan::sample()` 采样，所以
圆弧画出来是弧、不是角点之间的弦；曲率配色、`R xx.x mm / xxx deg` 标注、起终点
球都带上。**面板、脚本、别的节点发的路径都一样自动显示**，不需要额外开关。

要看到它，只需 RViz 里：

1. Displays 里有 `CompliancePath`（`MarkerArray`，话题 `/compliance_path_markers`）且勾选
   —— `w2_description/config/rviz/fullbody.rviz` 里已经配好；
2. Fixed Frame 能变换到路径的 frame（脚本用 `base_footprint`，面板默认 `base_link`；
   w2 的 Fixed Frame 是 `world`，跳数存在即可）。

**只画不动（真机跑之前先确认形状）**：

```bash
python3 run_compliance_z_path.py --shape circle --arc-radius 0.1 --preview-only
```

不进 COMPLIANCE、不动手臂、不写参数，只把轨迹预览发到 `/compliance_path_markers`
然后退出。RViz 里应看到蓝色圆弧 + `R 100.0 mm / 180deg` 标注 + 绿/红起终点。

> 脚本真正跑的时候**默认不再自己发**预览（控制器会发），否则两个发布者互相
> `DELETEALL` 会闪一下。要强制脚本发加 `--preview`；想先看几秒再动加
> `--preview-hold 3`。

**第一步：纯几何自检（不接机器人、不用 ROS）**

```bash
g++ -std=c++17 -O2 -I/usr/include/eigen3 \
    -Isrc/arms_ros2_control/libraries/arms_controller_common/include \
    tools/movec_selftest.cpp \
    src/arms_ros2_control/libraries/arms_controller_common/src/FSM/CompliancePath.cpp \
    -o /tmp/movec_selftest && /tmp/movec_selftest
```

直接编译**正在跑的那份 `CompliancePath.cpp`**，验证 50 项：半圆/优弧扫角、
圆心半径、采样点是否真在圆上、前馈切向、姿态 slerp、共线退化、切线连续不停车、
`lat_accel` 用弧半径限速、整圆必须两段。改动 `add_arc3` 后先跑这个。

**第二步：真机走圆弧（力控模式下）**

脚本也改成了三点接口，`--movec "起点 : 途径点 : 终点"`（可重复，多段自动首尾相接）：

```bash
# 一段半圆（R=100 mm）
python3 run_compliance_z_path.py --repeat 3 \
    --movec "0.70,0.20,0.95 : 0.80,0.30,0.95 : 0.70,0.40,0.95"

# 整圆 = 两段半圆（第二段起点必须等于第一段终点，否则直接报错）
python3 run_compliance_z_path.py --repeat 3 \
    --movec "0.70,0.20,0.95 : 0.80,0.30,0.95 : 0.70,0.40,0.95" \
    --movec "0.70,0.40,0.95 : 0.60,0.30,0.95 : 0.70,0.20,0.95"

# 老的两条形状生成器仍在（内部就是按三点算的）
python3 run_compliance_z_path.py --shape circle --arc-radius 0.1 --repeat 3

# 直线 → 90° 圆弧 → 直线：连接处相切，中间不停车
python3 run_compliance_z_path.py --shape arc-demo --arc-radius 0.1 --repeat 3
```

想自己拼任意角度时用 `--lead` / `--tail` 补两段**直线**：

```bash
# 直线 60 mm → 45° 圆弧（R=100 mm）→ 直线 100 mm，两处相接都是相切
python3 run_compliance_z_path.py --repeat 3 \
    --speed 0.04 --blend 0.001 \
    --lead "0.600,-0.500,0.9585" \
    --tail "0.8014214,-0.4000000,0.9585" \
    --movec "0.660,-0.500,0.9585 : 0.6982683,-0.4923880,0.9585 : 0.7307107,-0.4707107,0.9585"
```

| 选项 | 含义 |
|---|---|
| `--lead X,Y,Z` | 入段直线起点：从它直线走到第一段弧的起点 |
| `--tail X,Y,Z` | 出段直线终点：最后一段弧走完后直线走到它 |
| `--blend 0.001` | 非 0 → 整条路径一条梯形曲线，脚点**不停车**（要求接缝相切） |

`--movec` / `--lead` / `--tail` 的坐标都是**右臂**系（`base_footprint`），
执行左臂时自动镜像到 Y 的负侧 —— 和内置点列一致，不用自己算左右。

另外，路径的**第一段之前**控制器会自动补一条入段直线：从下发瞬间的实测 TCP
用同一条梯形曲线走到 P1（`path_prologue_*`），所以不必先把机器人摆到 P1 上；
但为了每次试验可比，还是建议先摆到 `--lead` 附近，让入段只有几厘米。

跑完终端直接给出圆弧验证表（与直线度同一套逻辑，只是把「横向偏差」换成
「径向偏差 `‖meas−center‖ − R`」）：

```
===== MoveC 圆弧径向偏差 =====
  弧     半径mm      扫角°     采样     径向max      RMS       终点      Z行程    判定
  1    100.0    180.0    601      0.35     0.21     0.02     0.41  PASS
  2    100.0    180.0    601      0.38     0.24     0.03     0.43  PASS
```

- 结果同时写入汇总 CSV 的 `arc_*` 列；
- 出图 `..._arc.png`（左：沿弧距离 vs 径向偏差；右：逐弧 max/RMS 柱状）；
- `--shape circle` 时直线度表会显示「无直线段」——正常，整条都是弧。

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

左右臂各自独立设置：`compliance_task_selection_left/right` 与
`compliance_force_setpoint_left/right`。某一侧没有力矩传感器时，该侧勾选的力控轴
不参与计算（速度置 0，保持不动）；另一侧不受影响。

```bash
# 左臂 X 轴力控 5 N，右臂全位控
ros2 param set /ocs2_arm_controller compliance_task_selection_left "[1,0,0,0,0,0]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint_left "[5.0,0.0,0.0,0.0,0.0,0.0]"
ros2 param set /ocs2_arm_controller compliance_task_selection_right "[0,0,0,0,0,0]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint_right "[0.0,0.0,0.0,0.0,0.0,0.0]"
```

或在 RViz **ComplianceForcePanel** 编辑后点 **应用设定**。参数每控制周期重读，**即时生效**。
旧全局参数 `compliance_task_selection` / `compliance_force_setpoint` 仍兼容：未提供侧参数时作为两侧初值，运行时修改会同步到两侧。

### 4. 退出

```bash
ros2 topic pub /fsm_command std_msgs/msg/Int32 "data: 2" -1
```

---

## RViz ComplianceForcePanel

预置于 `demo_ocs2.rviz` / `splitbody.rviz` / `fullbody.rviz` / `demo.rviz`。  
未显示：**Panels → Add Panel → ComplianceForcePanel**。

力控页合并为一张表，顶部用 **手臂** 下拉框切换 **左臂（L）** / **右臂（R）**；
两侧独立保存并同时下发。各列含义：

| 列 | 含义 | 写 | 读 |
|----|------|----|----|
| 力控 | S=1 力控 / S=0 位控 | `compliance_task_selection_left/right` | `task_selection_left/right[i]` |
| F_des | 目标力 [N/Nm] | `compliance_force_setpoint_left/right` | `force_setpoint_left/right[i]` |
| F_meas | 该臂实测力（任务轴系） | — | `force_measured_left/right[i]` |
| err | 该臂 F_des − F_meas | — | Panel 本地计算 |

某侧 FT 未启用时，该侧标题与力控轴会标红，F_meas/err 显示 `—`（控制器不计算该侧力控）。
轴序：`[Fx, Fy, Fz, Mx, My, Mz]`。力控/位控轴默认固定在 `header.frame_id`
（= `compliance_teleop_base_frame`，默认 `base_link`）；每侧可在手臂页用「力控/贴合轴系」下拉框
选择 `base` / `ee` / `surface` / `quat` / 静态 TF frame
（`compliance_task_frame_left/right`、`compliance_task_quat_left/right`），用于斜面法向等
固定接触系或纯反馈曲面跟随。每臂的力控、位控和贴合使用同一任务轴系。

| 控件 | 含义 | 写 | 读 |
|------|------|----|----|
| 力控/贴合轴系 L/R | 力/位控轴坐标系：`base` / `ee` / `surface` / `quat` / 静态 TF frame（只用旋转；`ee` 为实时 EE，`surface` 为去摩擦反馈法向） | `compliance_task_frame_left/right` | `task_frame[0/1]` |
| 四元数 x/y/z/w L/R | 相对 base 的固定四元数 `[x,y,z,w]`（内部归一化）；轴系选 `quat` 时才显示 | `compliance_task_quat_left/right` | `task_quat_left/right` |

面板下方的 **曲面贴合** 分组控制贴合外环（见下节），与力控轴共用同一个 **应用设定** 按钮：

| 控件 | 含义 | 写 | 读 |
|------|------|----|----|
| 曲面贴合 | 启用曲面贴合目标姿态偏置 | `compliance_align_enable` | `align_enabled` |
| 贴合方式 | `法向合力估计` / `力矩积分` 二选一 | `compliance_align_method` | `align_method` |
| 最大偏置角 | 可纠正的最大倾角 [°]（默认 15） | `compliance_align_max` [rad] | `align_max` |
| 回中速率 | 仅力矩积分模式：失接触后的偏置回中速率 [1/s] | `compliance_align_release` | `align_release` |
| 左臂偏置、右臂偏置 | 当前让位角 [°]（绿色正常 / 红色 = 已顶到上限） | — | `align_bias_left/right` |

悬停偏置读数可看到轴角向量；分组下方提示行会在旋转轴仍为力控（S=1）时变红警告。
`|偏置|` 显示为红色表示环境一直在推、贴合不到位（同诊断日志的 `align` 字段）。

OCS2FSMPanel 在 COMPLIANCE 下还提供 **软/中/硬** 刚度预设（写 `compliance_hybrid_*` 参数）。

---

## 辨识功能

RViz **ComplianceForcePanel** 把力控设定、位置环／接触链路辨识、末端负载辨识、
轨迹规划四件事做成四个标签页（**力控 / 辨识 / 负载 / 轨迹**），只留状态头常驻 ——
切到轨迹页时不会白占着力控表的高度。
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

进入 COMPLIANCE 不会自动切成全位控：控制器默认 `S=[1,0,0,0,0,0]`（具体以机器人
`compliance.yaml` 的左右侧参数为准；W2 默认右臂全位控）。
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
| `compliance_task_selection_left/right` | `float64[6]` | `[1,0,0,0,0,0]` | 左右臂各自 1=力控，0=位控 |
| `compliance_force_setpoint_left/right` | `float64[6]` | 全 0 | 左右臂目标力，仅该侧 S=1 轴生效；力各轴 ±20 N，力矩各轴 ±5 N·m |
| `compliance_task_selection` / `compliance_force_setpoint` | `float64[6]` | 同上 | 旧版兼容参数：作为两侧初值，运行时修改同步两侧 |

任一目标分量超限，`ros2 param set` 会返回失败并说明轴、数值和允许范围，整组目标保留原值。
参数服务返回 `successful=false`，终端输出 `Setting parameter failed`；本机 ROS CLI 此时退出码仍为 0，
自动化脚本应检查参数服务响应，不能仅依赖命令退出码。
边界值允许；NaN、无穷值、错误类型或非 6 维数组会被拒绝，即使该轴当前未启用力控。
启动 YAML 中的目标也进行相同检查，超限会导致控制器初始化失败。面板使用控制器发布的相同范围。
这是目标值校验，不包含实测接触力超限停机逻辑。

```bash
# Fx=21 N 超过 20 N，返回失败，原目标不变
ros2 param set /ocs2_arm_controller compliance_force_setpoint_left "[21.0,0.0,0.0,0.0,0.0,0.0]"
```

```bash
ros2 param get /ocs2_arm_controller compliance_task_selection_left
ros2 param get /ocs2_arm_controller compliance_task_selection_right
ros2 param list /ocs2_arm_controller | grep compliance
```

### 读取（话题）

| 话题 | 类型 | 频率 |
|------|------|------|
| `/compliance_force_status` | `arms_ros2_control_msgs/ComplianceForceStatus` | ~20 Hz（仅 COMPLIANCE） |
| `/left_current_pose`、`/left_current_target` | `geometry_msgs/PoseStamped` | 每控制周期（路径回放时 `current_target` 就是路径目标） |

```yaml
std_msgs/Header header
float64[6] task_selection          # 旧字段：两侧并集（兼容保留）
float64[6] force_setpoint          # 旧字段：左侧设定（兼容保留）
float64[6] task_selection_left     # 左臂 S 矩阵
float64[6] task_selection_right    # 右臂 S 矩阵
float64[6] force_setpoint_left     # 左臂目标力
float64[6] force_setpoint_right    # 右臂目标力
float64[6] force_measured_left    # 已含 force_feedback_sign
float64[6] force_measured_right
bool left_ft_active / right_ft_active
bool zero_cal_done
float64 force_feedback_sign       # 默认 -1.0
bool align_enabled                # 曲面贴合外环开关
float64 align_max / align_release
string[2] control_frame           # [0]=左 [1]=右，有效任务轴系名
float64[3] align_bias_left        # 左臂当前让位角（轴角向量，任务轴系）
float64[3] align_bias_right
string[2] task_frame              # [0]=左 [1]=右，有效任务轴系名（base / quat / TF frame）
float64[4] task_quat_left         # 固定任务轴系四元数 [x,y,z,w]（相对 base）
float64[4] task_quat_right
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
| `compliance_task_selection_left/right` | `[1,0,0,0,0,0]` | 左右臂 6 轴 S 矩阵 |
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
| `compliance_force_setpoint_left/right` | 全 0 | 左右臂目标力 [N, Nm] |
| `compliance_hybrid_force_damping` | `[5000,…,250]` | 力控 D；越大则同一误差下速度越小。启用伺服守卫时，实际 D 不低于 `stiffness_bound / outer_rate` |
| `compliance_hybrid_force_pos_stiffness` | 全 0 | 力控轴上的回弹（位控）刚度 [1/s]：`v -= K·行程`。0 = 纯导纳（现状：无恢复力，误差追不上时会漂到行程限位后停住）；旋转力控轴设 `0.5~2.0` 可稳定在有限偏置并在误差消失后回中 |
| `compliance_hybrid_force_realize_tol` | `0.25` | 响应守卫：实测/指令行程比低于此值视为"未实现"（设 `0` 关闭守卫） |
| `compliance_hybrid_force_stall_time` | `0.2` | 响应守卫：持续多久确认停滞 [s] |
| `compliance_hybrid_force_stall_release` | `1.0` | 响应守卫：确认停滞后的虚拟位移回退速率 [1/s]（决定重试节奏，≈ln(200)/该值 秒） |
| `compliance_hybrid_force_ki` | `2.0` | 积分增益，消重力残余 |
| `compliance_hybrid_force_ki_max` | `10.0` | 积分上限 |
| `compliance_hybrid_force_ki_leak` | `0.5` | 积分泄漏 [1/s]；拖拽振荡时调大（0.5–1.5） |
| `compliance_hybrid_force_deadband` | `0.5` | 力误差死区 |
| `compliance_hybrid_force_vel_damping` | `0.0`（关闭） | 力控轴速度阻尼 B：`v -= B·fade·J·q̇`，`fade = clamp(|v|/(force_vmax/3), 0, 1)`。稳态和低速力响应基本不受影响；高速时给 8~10 Hz 手腕/工具模态补阻尼，抑制力控方向的极限环。建议 0.3~0.8；B=0.5 时该模态的环路负阻尼约降 1/3~1/2。注意：fade≈1 时等效导纳降到 `1/(D(1+B))`，高速力响应的速度会慢约 `(1+B)` 倍 |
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

领先量定义为任务轴系下的 `TCP_command − TCP_measured`；旋转取两姿态的最短轴角向量（base 差分后旋转到任务轴系）。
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
| ① 标称偏转 | 你给的角度 `compliance_align_cmd_rpy`（任务轴系 RPY [rad]，默认 `base`） | 恒生效（为 0 时无影响） | 工件倾角已知时**直接命令**工具倾多少 |
| ② 贴合外环 | 由 `compliance_align_method` 选择：法向合力估计 / 力矩积分 | `compliance_align_enable`（法向模式也可用 `compliance_surface_orientation_align`） | 自动修正 ① 之后的残余贴合误差 |

`compliance_align_method` 取值：
- `force_normal`（默认）：纯力法向姿态跟踪，不积分腕部力矩，不依赖 $M=d\times F$ 的方向；
  支持接触点枢轴补偿、参考法向冻结、限速有界和阻尼复测。失去接触时保持偏置。
- `torque_admittance`：旧版腕部力矩误差导纳积分，保留旋转柔顺性；失接触时按
  `compliance_align_release` 回中，不做接触点位置补偿。

RViz 面板的「贴合方式」下拉框对应 `compliance_align_method`；控制器的 `align_method`
状态字段会回传当前模式，脚本也可以通过 `ros2 param set` 切换。

```
目标姿态 R_tgt  ←① R_bt·R(cmd)·R_btᵀ·R_tgt        （任务轴系 RPY，标称偏转）
                ←② R_bias · 上一步                 （base 系旋转，|θ_bias|≤align_max）
                → 位控轴(S=0) 用 K·Δx 跟踪
```

`R_bt` 是该臂任务轴系到 base 的旋转。以下量与力位控制共用 `compliance_task_frame_left/right`，默认 `base`。
- `compliance_align_cmd_rpy` / `/left|right_align_cmd` 的 RPY 轴；
- `align_bias_*` 遥测轴（任务轴系轴角向量）；
- 贴合法向取唯一选中的平移力控轴。

以下先说明默认的 `force_normal` 模式；`torque_admittance` 仍使用原来的腕部力矩导纳积分。
`force_normal` 模式**不积分腕部力矩**：接触点不在 TCP 时 $M=d\times F$，其方向与真实倾角无关，
积分会绕错误轴转到脱离接触。它改为：

- **法向估计**：`surface` 任务系取估计法向（见上节）；其他任务系（如 `left_tcp_offset`）
  取滤波后的接触合力方向（base 系，取与当前工具轴同向的符号）。非 `surface` 任务系在
  接触力接近设定值后，稳定 `compliance_surface_orientation_align_settle_time`
  （默认 0.3 s）窗口平均捕获参考法向；**转动过程中冻结参考法向**（不让实时合力拖着走，
  避免过冲/震荡）。**步进按目标姿态误差计算**（目标转到参考法向即停，不会因实测滞后/
  不可达而积分 windup）；**完成判定用实测姿态误差**，且要等目标与实测都进入容差并
  稳定一个 `settle_time` 窗口（线速度 < 5 mm/s、角速度 < 0.02 rad/s）后才复测实时力方向。
  若切向力仍超阈值，把参考法向朝窗口平均后的力方向做**阻尼更新**（每轮只改残差 25%，
  单轮 ≤1.15°，累计 ≤3.4°，最多 4 轮），收敛或到上限后锁存冻结参考。阻尼更新上限刻意
  压小：转动/位置补偿引起的滑动摩擦会把合力方向带偏，多轮追着合力转会把接触点带跑
  （实测曾累计追转 17° 仍不收敛）；锁存后不再改变参考、也不再被切向力抖动阻断 done
  （日志仍打印 |Ftan|）。失接触/切换轴系/改力控轴/开关贴合时重置。
  路径回放期间冻结整个贴合外环（不更新参考/偏置），已有偏置仍叠加到路径目标上，
  避免回放中 refine 改变姿态把直线拉弯。脚本还可用
  `compliance_surface_orientation_align_freeze=true` 在起点对准完成后永久冻结外环
  （仍继续把已有 bias 叠加到目标姿态），实现“只在起点贴合、后续移动不再贴合”。
  非 `surface` 任务系的切向力阈值只触发 refine 复测；refine 收敛或锁存后以
  “目标法向对齐 + 实测跟到位 + 稳定时间”判定 `force_align_done`，避免摩擦导致
  总切向力长期超阈而永远不完成。
- **旋转轴**：全 3D 最短轴 $\hat e\times\hat n$，不限单轴，曲面法向不在某固定平面内
  也能贴合；`compliance_align_curvature_direction` 仅为兼容保留，已不再限制旋转轴。
- **绕接触点旋转（切向防滑）**：由滤波后的接触力矩估计接触点在 TCP 系的位置
  （$M=r\times F$，带遗忘与岭正则的递推最小二乘；沿 $F$ 的分量在单一姿态不可观，
  先取最小范数）。**枢轴在捕获参考法向时快照一次并全程冻结**：转动 10° 量级时法
  方程在沿 $F$ 方向仍严重病态，实时跟踪 RLS 估计会在 100 mm 量级跳动，经
  $(I-R)r$ 放大为切向位置指令抖动，所以不做实时更新。目标位置补偿以捕获锚点为
  基准、按**目标姿态**（限速步进产生的平滑指令）计算：
  $\text{bias}_{\text{pos}} = \text{bias}_0 +
  (R_{\text{anchor,target}} - R_{\text{target}})\,r_{\text{local}}$；
  不能用实测姿态，否则实测角度噪声/结构振动会经杠杆 $r$ 在 500 Hz 直接回灌位置
  目标形成正反馈抖动。稳态实测=目标时接触点精确保持不动（补偿上限 0.30 m，接触点
  估计模长上限 0.40 m）。**建立锚点时会先把内部目标沿力控轴重定位到当前实测 TCP**：
  力控接近后旧目标与实测在力轴上可差几十~上百 mm，动态任务轴系一转，这段力轴偏移
  会投影到位置轴而被位置环当成切向误差，实测 10° 转动会甩出约 20 mm 并摩擦自激；
  重定位后转动不再带动力轴长杠杆。估计值打印在 `reference captured` 日志的
  `contact=[x y z] mm`；也可用 `compliance_surface_orientation_align_contact_offset`
  （TCP 系 [m]，非零时覆盖自动估计）。已知真实接触点时手动指定是把切向滑移压到
  最小的最直接方式。
- **限速/有界**：步进速率按角度误差比例减小：
  $\min(\text{max\_rate},\ \text{approach\_gain}\cdot\theta)$（近似一阶收敛，接近目标时
  减速，避免等速冲过），且总偏置角不超过上限（`compliance_align_enable` 下为
  `compliance_align_max`，仅 `compliance_surface_orientation_align` 下为
  `compliance_surface_orientation_align_max`）。
- **贴合完成判定**（`/compliance_force_status` 的 `left_force_align_done` /
  `right_force_align_done`）：实测角度误差 ≤
  `compliance_surface_orientation_align_deadband`、任务轴系切向力 ≤
  `compliance_surface_orientation_align_tangential_force_tol`，且连续满足 ≥
  `compliance_surface_orientation_align_hold_time`（进入稳定/已贴合后阈值放宽 1.5×
  滞回，避免边界抖动导致 done/lost 交替）。

两层都通过偏置**目标姿态**实现；任务轴系与选中的力控轴只决定旋转轴/方向。开启枢轴补偿时，目标位置还会叠加绕接触点的平移补偿（见上）；关闭时目标位置保持不变。

标称偏转有两个入口，**按需选一个**：

| 入口 | 速率 | 适用 |
|------|------|------|
| 参数 `compliance_align_cmd_rpy` | 变更时生效（`updateParam()` 有 1 s 兜底刷新） | 固定倾角、手调 |
| 话题 `/left_align_cmd`、`/right_align_cmd`（`std_msgs/Float64MultiArray[3]` = 任务轴系 RPY [rad]，默认 `base`） | **逐周期**（500 Hz 环路每拍读最新值） | 倾角随路径连续变化（曲面扫掠、锥面、变曲率） |

```bash
# 静态：绕工具 y 轴倾 5°
ros2 param set /ocs2_arm_controller compliance_align_cmd_rpy "[0.0, 0.0873, 0.0]"

# 逐周期流式（100~500 Hz 都可以，控制器每拍取最新一条）
ros2 topic pub -r 100 /left_align_cmd std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0873, 0.0]}"
```

话题一旦收到过合法消息（3 个有限值）就**覆盖**参数值，直到重新进入 COMPLIANCE（`enter()` 会清掉，回落到参数默认）。没有超时失效：流停了就保持最后的倾角。

它和 `align_enabled` 无关：只想要固定/流式倾角时不打开贴合；想让法向环再自动修残余时打开 `compliance_align_enable`（或 `compliance_surface_orientation_align`），两者叠加（都在**任务轴系**下；默认 base）。

为什么这样才鲁棒：

- **位控轴永远有增益**（$K\Delta x$），偏置是目标姿态而不是速度/力指令；环境给增益就收敛。
- 偏置有界（`align_max`，默认 15°）；法向环只按限速朝当前法向估计步进，不累积力矩误差，**不会因 $d\times F$ 绕错误轴 windup**。
- 不依赖接触点位置/物体质量/腕部力矩；接触丢失时保持当前偏置（不回弹），避免失接触瞬间姿态回退。
- 实测法向力小于 `compliance_surface_orientation_align_min_force`（默认 1 N；脚本轻压对准时可降到 0.1 N）或未完成校准时不做对准（`force_align_done=false`）。
- 可用 `compliance_surface_orientation_align_travel_limit`（默认 0=不额外限制）在贴合准备/对准阶段收紧力控轴虚拟行程；它与 `compliance_hybrid_force_xmax_lin` 不同，后者同时是实测位移安全限位，不应为贴合锁位而设到 1 mm。
- 未选或选择多个平移力控轴时无法确定唯一贴合法向，暂停对准；平移力控仍照常执行。
- 关闭/开启贴合、切换任务轴系、重新清零传感器及重新进入 COMPLIANCE 时清零偏置和完成状态。
- 该环只改目标姿态，不改变目标位置，也不改变路径回放速度。

**要求：`rx/ry/rz` 用 `S=0`。** 外环负责偏置，位控负责跟踪；若这三轴仍是 `S=1`，外环偏置的目标位姿没有任何位控轴去跟，会打节流 WARN 提醒。曲面追踪时，路径/遥操作照常给 `target`，外环只叠加姿态偏置。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_align_cmd_rpy` | `[0, 0, 0]` | 标称偏转（任务轴系 RPY [rad]，默认 `base`），开环叠加 |
| `compliance_align_method` | `force_normal` | 贴合方式：`force_normal` 法向合力估计；`torque_admittance` 力矩积分导纳 |
| `compliance_align_enable` | `false` | 启用贴合外环（旋转轴需 `S=0`）；RViz「曲面贴合」写此参数 |
| `compliance_surface_orientation_align` | `false` | 同一套法向跟踪的独立开关（脚本用）；与上面任一为真即启用 |
| `compliance_align_max` | `0.26` | 姿态偏置上限 [rad]（15°） |
| `compliance_surface_orientation_align_max_rate` | `0.15` | 法向跟踪最大角速度 [rad/s] |
| `compliance_surface_orientation_align_deadband` | `0.01` | 贴合完成角度容差 [rad]（≈0.57°） |
| `compliance_surface_orientation_align_max` | `1.0` | 纯法向环偏置上限 [rad]（仅该开关启用时） |
| `compliance_surface_orientation_align_tangential_force_tol` | `0.15` | 贴合完成切向力上限 [N] |
| `compliance_surface_orientation_align_min_force` | `1.0` | 贴合接触判定最小法向力 [N]；轻压/锁位对准可设 0.1 |
| `compliance_surface_orientation_align_travel_limit` | `0.0` | 贴合准备/对准阶段力控轴虚拟行程上限 [m]；0=仅用 `compliance_hybrid_force_xmax_lin`；锁位对准脚本设 0.001 |
| `compliance_surface_orientation_align_hold_time` | `2.0` | 贴合完成连续满足时间 [s] |
| `compliance_surface_orientation_align_settle_time` | `0.3` | 捕获参考法向前需要的稳定接触时间 [s] |
| `compliance_surface_orientation_align_approach_gain` | `0.8` | 比例接近增益 [1/s]：速率 = min(max_rate, gain×角度误差) |
| `compliance_surface_orientation_align_contact_offset` | `[0, 0, 0]` | 手动接触点偏移（TCP 系 [m]）；全 0 时由力矩/力自动估计 |
| `compliance_surface_orientation_align_pivot_compensation` | `true` | 是否在姿态旋转时绕接触点平移目标位置（关闭则绕 TCP 旋转） |
| `compliance_surface_orientation_align_freeze` | `false` | 冻结贴合外环更新但保留并叠加当前 bias（脚本起点对准后冻结用） |
| `compliance_surface_orientation_align_during_path` | `false` | 路径回放期间仍更新贴合外环（配合 `task_frame=surface` 持续估计法向，保持切线姿态） |
| `compliance_align_curvature_direction` | `[0, 0, 0]` | 已弃用（仅为兼容保留，已忽略）；贴合始终全 3D 最短轴对齐 |
| `compliance_align_release` / `compliance_align_torque_deadband` / `compliance_align_rotational_damping` / `compliance_align_integral_gain` | — | 仅在 `compliance_align_method=torque_admittance` 生效：回中速率、力矩死区、旋转导纳阻尼、积分增益兼容项 |

在手臂页选择力控/贴合轴系并配置贴合外环，点击 **应用设定**。面板同时显示
左右臂当前让位角并提示旋转轴是否已改为位控。也可以直接 `ros2 param set`：

```bash
ros2 param set /ocs2_arm_controller compliance_align_enable true
ros2 param set /ocs2_arm_controller compliance_align_method torque_admittance
ros2 param set /ocs2_arm_controller compliance_align_max 0.26      # 15°
# 切回默认的力法向估计：
ros2 param set /ocs2_arm_controller compliance_align_method force_normal
```

遥测：`/compliance_force_status` 的 `control_frame[0/1]`（左/右有效任务轴系） / `align_enabled` / `align_method` / `align_max` /
`align_release` / `align_bias_left[3]` / `align_bias_right[3]`（任务轴系
轴角向量，模长即让位角） / `left_force_align_done` / `right_force_align_done`；
`task_frame[0/1]` 与 `task_quat_left/right` 报告固定任务轴系。
`force_measured_left/right` 与 `force_setpoint_*` 都在各自任务轴系下。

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

力控/位控轴默认使用 `compliance_teleop_base_frame`（默认取模型 `baseFrame`），也可用
左右臂独立的固定任务轴系（见下节）。力矩参考点为受控 TCP；`compliance_gravity_frame`
只用于计算重力方向，不作为力控坐标系。TF 不可用时仅允许使用模型中同名传感器框架的
FK；两种方式都失败或结果非有限时转入 HOLD。

#### 任务轴系（`compliance_task_frame_left/right`）

左右臂各自可以配置力控/位控轴所在的坐标系（只使用旋转，不使用原点；左右独立）：

| 值 | 含义 |
|----|------|
| `base` / 空 / 与 `compliance_teleop_base_frame` 同名 | 固定 base/teleop 系（默认，行为与原版一致） |
| `quat` | 使用 `compliance_task_quat_left/right` 给出的相对 base 固定四元数 `[x,y,z,w]`（内部归一化） |
| `ee` | 实时被控 EE 姿态（随末端姿态连续变化）；配合贴合外环做纯反馈曲面连续控制 |
| `surface` | **去摩擦纯反馈曲面法向**：用接触力减去实测滑动方向的摩擦分量后估计法向，并动态旋转任务轴系 |
| 其他 TF frame 名（静态 TF，如 `left_plane`） | 查 TF 的 `base ← frame` 旋转；一次解析成功后锁定，不随末端姿态变化 |

- `S`、`F_des`、力/力矩实测、死区、积分、虚拟行程、软件限位、stall 判定全部在任务轴系中
  解释；控制律在任务轴系算完后转回 base 再送雅可比/碰撞/关节限位，IK 不变。
- **斜面法向轴控制**：把任务轴系的 Z（或 X/Y）对齐斜面法向，勾选对应力控轴（如 `Fz`），
  切向两轴保持位控，即可沿斜面法向力控并在斜面内定位/滑动。法向由固定任务轴系给出，
  不依赖末端朝向；末端姿态仍可由贴合/位控单独控制。
- **纯反馈曲面连续控制**：`compliance_task_frame_left/right = ee`（或动态 TF，如
  `left_tcp_offset`）+ `compliance_align_enable = true`，选唯一平移力控轴（如 `Fx`）作为
  贴合法向，旋转轴 `S=0`。法向环用滤波后的接触合力方向（base 系）按限速把目标力控轴
  朝该方向旋转，不积分腕部力矩；任务轴系随当前 EE 姿态同步旋转，力控轴会跟随工具法向
  连续变化。适合平面/斜面和可产生接触力的曲面；接触点偏移不影响合力方向。
  （旧版的 `compliance_align_curvature_direction` 单轴限制已取消：曲面法向不一定在
  固定平面内，外环始终按实测工具轴与参考法向做全 3D 最短轴对齐。）
- **带移动摩擦的纯反馈曲面法向**：`compliance_task_frame_* = surface` 时，唯一选中的平移
  力控轴作为法向轴。用滤波后的实测末端线速度方向 $\hat t$ 去除滑动摩擦分量，
  $f_\perp=f-(f\cdot\hat t)\hat t$。保留速度的坡度分量，才能跟踪沿行进方向变化的法向。
  法向力和投影后合力均需达到 1 N，切向速度至少 3 mm/s，法向速度绝对值不超过切向速度的一半。
  不满足条件时暂停修正。初始方向取实测 EE 姿态，接触后法向按 60 ms 时间常数滤波，限速 0.8 rad/s。
  软材料压陷、打滑或末端旋转导致 TCP 速度偏离接触点速度时，估计会有偏差。
- 修改 `compliance_task_frame_*` 或 `compliance_task_quat_*` 时，该侧会清空力/位控积分、
  行程与 workspace 参考并重捕获目标（`pending_retarget`），下一次控制周期生效；`ee` 模式
  随姿态连续旋转时只把按轴保存的向量状态做坐标旋转，不重置会话。
- 自定义 TF 不可用时打节流 WARN 并保留上一次有效旋转。
- 在 RViz 的「力控/贴合轴系」中选择基座、末端、曲面法向、固定四元数或 TF 帧。仅选择固定四元数时显示 x/y/z/w。需要自动修正姿态时，再勾选「曲面贴合」，在「贴合方式」中选择「法向合力估计」或「力矩积分」，点击「应用设定」。
- 服务 `/set_task_axis_frame`（`arms_ros2_control_msgs/srv/SetTaskAxisFrame`，与
  `/set_surface_tracking` 同级别、控制器常驻）供 headless 启动/脚本设置任务轴系，
  不切换 FSM：

```bash
# 左右臂都设为固定四元数（x,y,z,w）
ros2 service call /set_task_axis_frame arms_ros2_control_msgs/srv/SetTaskAxisFrame \
  "{left_frame: quat, right_frame: quat, \
    left_quat: [0.0, 0.0, 0.0, 1.0], right_quat: [0.0, 0.0, 0.0, 1.0]}"

# 左右臂都设为实时 EE（纯反馈曲面连续控制，配合 compliance_align_enable）
ros2 service call /set_task_axis_frame arms_ros2_control_msgs/srv/SetTaskAxisFrame \
  "{left_frame: ee, right_frame: ee}"

# 单臂设为静态 TF frame；空串表示该臂保持不变
ros2 service call /set_task_axis_frame arms_ros2_control_msgs/srv/SetTaskAxisFrame \
  "{left_frame: left_plane, right_frame: ''}"
```

服务请求字段 `left_frame` / `right_frame` 取 `base` / `ee` / `surface` / `quat` / TF frame 名
（空 = 该臂不变），`left_quat` / `right_quat` 为 `[x,y,z,w]`；`frame == quat` 时校验并归一化
四元数，参数原子更新。返回 `success/message`；不改变 FSM 状态，下一次参数刷新/控制周期生效。

#### 旧配置迁移

原 `compliance_control_frame` 及其左右臂参数已移除。状态消息中的 `control_frame` 保留为
`task_frame` 的同值字段。原先力控用 base、贴合用 ee 的配置，升级后两者默认都用 base。
如果改选 ee，力控方向也会随工具旋转。复用旧的 RPY 指令前，请核对坐标系和力控方向。

`force_normal` 贴合外环不积分腕部力矩：接触丢失时保持当前法向偏置（避免回弹造成反复接触），
关闭／开启贴合、切换任务轴系、重新清零传感器、取消/重选力控轴及重新进入 COMPLIANCE
会重置偏置和完成状态。`torque_admittance` 模式则按原有导纳积分运行，失接触时按
`compliance_align_release` 回中。关闭贴合后恢复原始目标位姿，由现有位置控制限速／加速度处理跟踪过程。

### 鲁棒导纳：响应守卫

力控轴的信号链是 `wrench → err → 1/D 速度 → 逆解 → 关节位置指令`，**到这里就断了**——闭环必须由环境合上。力轴的环境能合上（压深必然增加反力），力矩轴常常合不上，那条通路就变成开环积分器：误差恒定、位置指令无界累积。

- **总指令行程有界**：伺服守卫启用时累计最终 FK 指令增量；关闭时沿用导纳速度积分。它限制会话内总行程；指令相对实测的瞬时领先量由独立伺服守卫限制。
- **响应守卫**：累积行程比 `实测/指令` ≈ 0（请求了但没动）持续 `stall_time` → **保持、不升级**，并让虚拟位移缓慢回退以自动重试。用累积行程比而非瞬时速度比，避免被底层位置环延迟误判。

### 关节限幅与求解

#### 实测工作空间越界保护

对 **S=1 的力控方向**，每周期由实测关节位置计算 TCP 位姿，在双臂混合控制求解前检查：

- 每个方向启用时，以该时刻的实测位姿作为参考；目标位姿更新不会移动这个参考。
- 平移逐轴比较参考点的偏移；旋转按任务轴系各轴分别累加**实测姿态的逐周期增量**（小角度旋转向量），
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
- 分体模式每条臂的 7 个变量；全身模式（`compliance_waist_mode: qp_gated / qp_always`）
  用 `[body_joint1..4, 左7, 右7]` 的联合变量；`qp_gated` 下腰部列按门控在 0~4 列之间切换。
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
| 全身 | `ocs2_wbc_controller`（`joints` 含 `body_joint1~4`） | `compliance_waist_mode: qp_gated / qp_always` → **联合 QP**（腰部 + 双臂一次求解） | `qp_gated` 按需参与；`qp_always` 常驻；`follow_target` 仅 yaw |

分体模式判定在 `jointWaistSolveActive()`：`waistQpRequested() && waist_qp_active_`。
`waistQpRequested()` 只认 `qp_gated` / `qp_always`；`waist_qp_active_` 在 gated 模式下
由条件数、关节限位余量和伸展比共同决定。没有腰关节时恒为 false，因此分体模式始终
走每臂 DLS/QP，求解器选择保持独立；最终位置指令仍经过共同的伺服守卫。

#### 全身模式的联合求解（`compliance_waist_mode: qp_gated / qp_always`）

`ocs2_wbc_controller` 的关节包含腰部时，COMPLIANCE 可以把**腰部与双臂放进同一个 QP**。
`body_joint1-3` 是三连杆升降/俯仰（l1=0.322, l2=0.355），`body_joint4` 是 yaw：

```
变量  x = [ q̇_body1..4 , q̇_left(7) , q̇_right(7) ]   (qp_gated 可为 0~4 个腰列)

min   Σ_arm ‖ W (J_arm · x − v_des) ‖²
      + λ²‖q̇_arm‖²
      + Σ_waist (λ·w_waist)²·q̇_waist²
s.t.  |q̇_arm,i| ≤ vmax_i                (关节限位/6-7 轴耦合边界的软减速盒)
      |q̇_yaw| ≤ compliance_waist_rate
      |q̇_body1-3| ≤ compliance_waist_lift_rate
      q_yaw + q̇_yaw·dt ∈ ±compliance_waist_soft_limit
      q_body1-3 + q̇_body1-3·dt ∈ URDF 限位内缩 compliance_waist_lift_limit_margin
```

- 腰部的雅可比列由 `ArmKinematics::computeAuxJacobian()` 取（`LOCAL_WORLD_ALIGNED`、
  两臂各自的末端帧），它同时出现在两臂的任务行里——所以必须一次求解；按臂分开解
  会得到两个互相矛盾的腰速度。
- 分配比例：yaw 用 `compliance_qp_waist_weight`（默认 20），`body_joint1-3` 用
  `compliance_qp_waist_lift_weight`（默认 5）。<1 更愿意用腰，>1 更保守。注意腰的
  力臂 r（末端到腰轴的水平距离）会把 `q̇_waist` 放大成末端速度 `r·ω`，权重不要按
  关节速度的量级去拍。mock 10 cm Z- 扫描（home_1、yaw=20、lift_rate=0.08）：

  | lift_weight | Z- 到达/横向 | 腰1-3 行程 | 峰值速度 |
  |---:|---:|---:|---:|
  | 5  | 99.6 / 0.14 mm | 7.05° | 3.07°/s |
  | 10 | 98.1 / 0.81 mm | 7.95° | 4.72°/s |
  | 15 | 95.9 / 1.68 mm | 8.28° | 4.59°/s |
  | 20 | 93.3 / 2.46 mm FAIL | 7.86° | 4.01°/s |
  | 50 | 80.9 / 3.85 mm FAIL | 4.34° | 2.01°/s |

  `5` 是拐点：继续加大权重不会减小腰行程，反而让手臂更贴限位、跟踪变差；20 起 FAIL。
  5 cm 六方向在 5 / 10 下全部 PASS（最大横向 0.12 / 0.18 mm）。
- 腰部速度上限：`compliance_waist_lift_rate` 直接限制 `body_joint1-3` 的峰值速度。
  lift=5、10 cm Z- 实测：

  | lift_rate | 30 mm/s 到达/横向 | 50 mm/s 到达/横向 | 峰值（30/50 mm/s） |
  |---:|---:|---:|---:|
  | 0.03 | 99.2 / 0.30 mm | 98.4 / 0.65 mm | 1.81 / 1.88 °/s |
  | 0.04 | 99.5 / 0.19 mm | 99.3 / 0.25 mm | 2.34 / 2.38 °/s |
  | 0.05 | 99.6 / 0.14 mm | 99.6 / 0.22 mm | 2.88 / 3.16 °/s |
  | 0.08 | 99.6 / 0.14 mm | 99.6 / 0.22 mm | 3.07 / 3.06 °/s |

  `0.04` 是兼容 30~50 mm/s 的拐点：50 mm/s 下 99.3 / 0.25 mm，峰值 2.38°/s；`0.05`
  只多 0.3 mm 到达但峰值高 33%；`0.03` 在 50 mm/s 掉到 98.4 / 0.65 mm。5 cm 六方向
  在 50 mm/s 下 0.04 / 0.05 均 PASS，最大横向 0.19 mm。推荐 0.04。注意腰总行程约 7°
  是 10 cm Z- 的几何需求，降 rate 只限峰值速度，不会减少总行程。
- 输出仍然是**位置指令**（`hold_positions_` 积分），软限位直接作为速度盒约束，
  最终下发量还需经过关节数值保护和双臂／腰部共用的伺服领先量守卫；守卫按共同路径比例缩放。
- **逐轴限位进盒**：两臂 14 个关节沿用 `vmax_up/dn`（URDF 限位 +
  `compliance_hybrid_joint_limit_margin` + 6/7 轴 L1 耦合的软减速）；yaw 的位置盒取
  `URDF 限位 ∩ compliance_waist_soft_limit`，速度盒取 `min(compliance_waist_rate, URDF
  velocityLimit)`；`body_joint1-3` 的位置盒取 `URDF 限位 ± compliance_waist_lift_limit_margin`，
  速度盒取 `min(compliance_waist_lift_rate, URDF velocityLimit)`。配置的软限位只能收紧、
  不能放大 URDF 限位。
- 只要模式请求腰部进 QP（`qp_gated` / `qp_always`），联合求解固定使用 QP：
  `compliance_hybrid_inverse_method` 只对单臂求解有效；腰部参与时会日志告警说明
  该项被忽略。
- `manual` / `follow_target` / `off` 保留：它们不走 QP，由独立的腰通道驱动；
  `qp_gated` 门控关闭时 yaw 仍按 `follow_target` 逻辑跟随目标方位，`body_joint1-3`
  保持当前指令。

#### 腰部实测速度前馈（联合 QP，`compliance_waist_ff_enable`）

联合 QP 的任务行里，腰的列用的是**本拍要下发的**腰速度，等于假设腰会照做。
真机上腰没有关节级闭环、限速更小、伺服更重，兑现不了的那部分直接变成末端误差
（实测 5 cm 水平轴：腰参与 1.6–2.0 mm，`compliance_waist_mode: off` 只有 0.1–0.5 mm）。

补偿采用**两段式**，关键是补偿项**不能**进联合 QP 的 RHS：

```
① 误差 → 联合 QP（RHS 不变）→ 只取腰的 q̇，积分下发（与原来完全一致）
② 腰的实测速度 → 每条臂单独解 7 变量：
      J_a·q̇_a = v_des − J_w·q̇_meas
```

- 第 ② 步里腰不是变量而是已知常量 → **不存在反馈回腰的路径**；
- 若把补偿写进联合 QP 的 RHS（把「上拍指令 − 本拍实测」加回去），腰会跟着
  RHS 一起长大：`q̇_cmd ← q̇_cmd + (q̇_cmd_prev − q̇_meas)` 是一个增益 ≈1 的
  积分器，真机上会撞限速后来回翻（实测横向从 1.6 mm 恶化到 6–8 mm）；
- 腰的分配行为、门控、限速全部不变，变的只是手臂怎么补；
- 速度状态接口缺失时补偿为 0（退回原行为）；
- 默认关闭（`compliance_waist_ff_enable: false`），可在线上开关。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_waist_ff_enable` | `true` | 手臂按腰部**实测**速度补偿（两段式）；需速度状态接口 |
| `compliance_waist_ff_vel_scale` | `0.0062112` | 速度接口 → 关节 rad/s。w2 上报的是**电机侧 rad/s**，需 ÷161（实测等效 150~162） |
| `compliance_waist_ff_tau` | `0.03` | 实测腰速一阶低通 [s]，压掉 int16 量化台阶 |
| `compliance_waist_ff_max` | `0.03` | 前馈幅值硬上限 [m/s]；超限夹幅并告警 |

> **前提：控制器必须声明 `velocity` 状态接口。**
> `w2` 的 `ocs2_wbc_controller` 原先只声明了 `position`，导致
> `joint_velocity_state_interface_` 为空、`waist_ff_valid_` 恒为 `false` ——
> 打开 `compliance_waist_ff_enable` 也**静默无效**。现已在
> `w2_description/.../common.yaml` 补上 `velocity`，并在接口缺失时打
> `WARN`（`COMPLIANCE waist ff: 控制器未声明 velocity 状态接口，前馈不生效`）。
> 验证方法：`ros2 control list_controllers -v` 看 `ocs2_wbc_controller` 的
> claimed interfaces 里有没有 `body_joint*/velocity`。

#### 腰速指令平滑（插补，`compliance_waist_alloc_tau`）

实测（5 cm X+ / 30 mm/s）末端残差 `dz = 实测Z − 指令Z` 与腰速 `body_qd2` 的最佳
相关是 **lag=+90~100 ms、r=−0.92**，峰峰值 4.8 mm ≈ `∫(J_w·q̇_w)/K_eff`
（0.033 rad/s × 0.7 m = 23 mm/s，除以 K_eff 4.71 1/s = 4.9 mm）。
也就是说：**误差不是腰走得太远，而是腰和手臂并联到同一个末端自由度、带宽差
一大截，起步那 0.2~0.4 s 的差速滞后被末端看到了。**

做法（`compliance_waist_alloc_tau > 0` 时）：

```
① 误差 → 联合 QP → 腰速 q̇_w、手臂速度
② q̇_w 过一阶低通 τ → q̇_w,filt     （腰只吃低频）
③ J_a·q̇_a = v_des − J_w·q̇_w,filt （手臂补剩下的高频）
④ 腰按 q̇_w,filt 积分下发
```

两边加起来仍等于 `v_des`，所以末端不会被拉偏；腰的速度指令变成慢变信号，
它自己的伺服能跟上，不再有兑现不了的台阶。`τ=0`（默认）完全退回原路径
（直接用联合 QP 给的手臂列，不重解）。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_waist_alloc_tau` | `0.0` | 腰速指令一阶低通时间常数 [s]；`0` = 不过滤。建议从 `0.2`~`0.4` 试 |

#### `qp_gated` 门控

`qp_gated` 每 10 个控制周期（20 ms）评估一次，满足任一条件即 ENGAGE：

- 手臂雅可比条件数 `σmax/σmin > compliance_waist_cond_max`（默认 12）；
- 两臂任一关节到最近限位 < `compliance_waist_gate_joint_margin`（默认 0.10 rad）；
- 肩（joint2 原点）→ 腕（joint6 原点）当前伸展比 > `compliance_waist_gate_reach_ratio`
  （默认 0.90；最大伸展 `compliance_arm_max_reach` 默认 0.602 m）。

释放带滞回：条件数回落到 0.8×门槛、限位余量回到 1.5×门槛、伸展比回到 0.95×门槛
才 RELEASE。ENGAGE/RELEASE 各打一条日志；`qp_always` 跳过门控，4 个腰关节常驻。
前端在 **`OCS2FSMPanel`** 的「腰部模式 / 联合 QP」两个下拉框里在线切换（排版与配色
直接复用同一个面板里的 WBC「身体模式 / 头部模式」，只在 COMPLIANCE 状态下显示）：

| 选项 | 参数 | 行为 |
|------|------|------|
| 自由 | `qp_always` | 腰1-4 常驻联合 QP，可主动分担手臂负载 |
| 被动 | `qp_gated` | 平时保持当前指令，满足门控条件才进 QP（默认） |
| 联合 QP 双臂 / 左臂 / 右臂 | `compliance_joint_solve_arms` | 联合 QP 追踪哪只手的 target；选单臂时另一侧关节冻结 |

选中即写参数（不经过「应用设定」，所以不会把力控轴 / F_des 的未保存编辑一起提交）；
写入失败会回读控制器真值，不猜上一个值。控制器返回其它取值（`follow_target` /
`manual` / `off`）时下拉框用 placeholder 如实显示「其他：…」。分体
`/ocs2_arm_controller` 没有腰部关节，两个下拉框会被禁用并提示。

> 2026-12-09 从 `ComplianceForcePanel` 迁到 `OCS2FSMPanel`：腰部模式本质是全身层面
> 的一次性设置，和「身体模式」放在一起比塞在力控面板里更好找。

#### 联合 QP 只优化哪只手（`compliance_joint_solve_arms`）

默认联合 QP 会把**两条臂的 6 维任务行一起**放进去，腰部同时服务两只手。
只有一侧在接触/调试时，这一侧的运动会被另一侧的目标「拖」：另一侧任务行也在
抢腰，结果两只手都跟不上。`compliance_joint_solve_arms` 把参与求解的手臂变成
可选项（面板「联合 QP」下拉框：双臂 / 左臂 / 右臂，即时生效）：

```
x = [ q̇_waist(N) | q̇_selected(7) ]        ← 只含被选中的那一侧
min  ‖ W (J_arm·x − v_des) ‖² + λ²‖q̇_arm‖² + Σ (λ·w_waist)²·q̇_waist²
```

| 取值 | 行为 |
|------|------|
| `both`（默认） | 腰部 + 双臂一次求解，腰在两只手之间分配 |
| `left` / `right` | 只有该侧手臂进 QP；另一侧 `solve_[]` 被跳过，`hold_positions_` 不变（关节指令冻结），也不调用 `finalizeArmSolve()` |

被排除那侧的 `qdot_prev` 会被清零，避免速度阻尼项 `v_ee_fb = J·qdot_prev` 拿着
冻结前的陈旧速度继续生效。

**安全边界**：冻结的是**关节**，不是末端。腰部仍会为被选中的手运动，被冻结的
那条手臂会随腰整体平移；那一侧的力控也停止调节（关节不动 → `v_des` 不会被积分），
接触力只能靠环境自身稳定。另外该侧路径回放的「跟不上」守卫会因目标推进而实测
不动而中止回放，属预期行为。

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_joint_solve_arms` | `both` | `both` / `left` / `right`；非法值退回 `both` |

| 参数 | 默认 | 说明 |
|------|------|------|
| `compliance_qp_waist_weight` | `20.0` | yaw 正则倍数（相对手臂 λ） |
| `compliance_qp_waist_lift_weight` | `5.0` | body_joint1-3 正则倍数；10 cm 实测 5 最佳，10/15 更保守但跟踪变差，50 不可达 |
| `compliance_waist_rate` | `0.12` | yaw 速度盒 [rad/s] |
| `compliance_waist_lift_rate` | `0.04` | body_joint1-3 速度盒 [rad/s]；兼容 30~50 mm/s 的推荐值 |
| `compliance_waist_lift_limit_margin` | `0.05` | body_joint1-3 的 URDF 限位内缩 [rad] |
| `compliance_waist_gate_joint_margin` | `0.10` | 关节余量触发门控 [rad] |
| `compliance_waist_gate_reach_ratio` | `0.90` | 伸展比触发门控 |
| `compliance_arm_max_reach` | `0.602` | 肩-腕最大距离 [m] |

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
| `compliance_teleop_base_frame` | `.info` 的 `model_information.baseFrame`（随机型/模式：base_footprint / arm_base / …） | 力/位控与位姿参考系（勿在 yaml 硬编码覆盖） |
| `compliance_task_frame_left/right` | `base` | 左/右臂任务轴系（力控/位控的 S、F_des、限位、行程所在坐标系）：`base`/空/与 base frame 同名 = base 系；`ee` = 实时 EE 姿态；`surface` = 接触力去切向摩擦投影反馈法向；`quat` = 使用 `compliance_task_quat_left/right`；其他 = 静态 TF frame 名（只用旋转不用原点） |
| `compliance_task_quat_left/right` | `[0, 0, 0, 1]` | 固定任务轴系相对 base 的四元数 `[x,y,z,w]`；仅 `task_frame` 为 `quat` 时生效 |
| `compliance_gravity_frame` | `world` | 重力补偿参考系 |

---

## 常用场景

**纯位姿跟踪**（默认）：S 矩阵保持默认，拖拽 marker；力控轴维持 F_des=0。

**全轴浮动（左臂导纳，右臂全位控）**：
```bash
ros2 param set /ocs2_arm_controller compliance_task_selection_left "[1,1,1,1,1,1]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint_left "[0.0,0.0,0.0,0.0,0.0,0.0]"
ros2 param set /ocs2_arm_controller compliance_task_selection_right "[0,0,0,0,0,0]"
```

**接触力控（左臂 X 向 5 N，其余位控）**：
```bash
ros2 param set /ocs2_arm_controller compliance_task_selection_left "[1,0,0,0,0,0]"
ros2 param set /ocs2_arm_controller compliance_force_setpoint_left "[5.0,0.0,0.0,0.0,0.0,0.0]"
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
| `align` | 纯力法向姿态偏置轴角向量 [rad]（模长 = 当前让位角） | 顶到 `\|align\|=align_max` = 法向偏差超过可纠正上限；恒为 0 = 未启用或已对准 |
| `tcp_gap` | 实测末端 vs 当前缓存指令末端的平移／旋转距离（m/rad）；该诊断输出早于最终伺服守卫 | 增大可能来自位置环延迟、承载偏差或硬件跟踪误差；结合最终 `servo guard` 领先量日志判断 |


---

## 编译

```bash
colcon build --packages-select arms_ros2_control_msgs arms_rviz_control_plugin ocs2_arm_controller --symlink-install
source install/setup.bash
```
