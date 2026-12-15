# arms_target_manager

机械臂 / 人形机器人目标管理器。**它是"目标位姿"的唯一入口与唯一出口**：
接收多个来源（VR、RViz 拖拽、摇杆/键盘、其它程序）的目标意图，仲裁控制权，
换算到下游约定的坐标系后统一发布。

分体与全身控制的双臂耦合 marker 采用相同的预览规则。耦合时拖动一侧，另一侧用相对位姿同步预览。
Marker 在收到控制器状态时，根据实际存在的发布者自动选择 `ocs2_arm_controller/current_state` 或 `ocs2_wbc_controller/current_state`，两路同时可用时采用全身状态。

## 文档

| 文档 | 内容 |
|---|---|
| [doc/01-包结构与代码逻辑.md](doc/01-包结构与代码逻辑.md) | 分层、目标链路、控制权仲裁、坐标系、marker 显示、统一入口、扩展清单 |
| [doc/02-VR代码逻辑.md](doc/02-VR代码逻辑.md) | VR 五模块职责、状态模型、数据流、单一路径设计、全身映射数学、不变量 |
| [doc/03-VR操作手册.md](doc/03-VR操作手册.md) | 组合键总表、常用流程、日志速查、排查表、参数速查 |

## 能力

| 能力 | 说明 |
|---|---|
| RViz 交互 marker | 五个目标（左/右臂、头、胸、底盘）可在 RViz 中直接拖动 |
| 控制权仲裁 | 同一通道同一时刻只允许一个来源写；RViz 拖动优先，松手自动交还 |
| 摇杆/键盘 | `control_input` 速度流，按 `linear_scale` / `angular_scale` 放大 |
| VR 遥操作 | 普通模式相对映射 + 全身模式骨架绝对映射，共用一份状态 |
| 状态上报 | `teleop/mode_state`（`Reliable` + `TransientLocal`），供 HUD / 灵巧手读取 |

## 目标话题

| 通道 | 连续 | 单次 |
|---|---|---|
| 左臂 | `left_target` | `left_target/stamped` |
| 右臂 | `right_target` | `right_target/stamped` |
| 头部 | `head_target` | `head_target/stamped` |
| 胸部 | `body_target` | `body_target/stamped` |
| 底盘 | `base_target` | `base_target/stamped` |
| 双臂合成 | — | `dual_target/stamped`（`nav_msgs/Path`） |

全部为相对名，靠节点命名空间隔离多机器人。

VR/光学/镜像输入（如 `teleop/left_ee_pose`、`teleop/controller_state`、`teleop/optical_r0_*`、`teleop/mirror_mode`）同样使用相对名，跟随 ATM 节点命名空间。

## 构建与测试

```bash
cd ~/fa_w2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select arms_target_manager \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select arms_target_manager
colcon test-result --test-result-base build/arms_target_manager
```

## 启动

通过控制器 launch 文件启动（会自动包含本节点）：

```bash
ros2 launch ocs2_arm_controller demo.launch.py robot:=cr5
```

`enable_vr=false` 时退化为纯 RViz / 摇杆目标管理器。

### 下游速度流话题补充（`PoseBasedReferenceManager`）

- 除 `left|right|body|head_target/twist`（裸 `Twist`，基座系）外，也支持带 `header.frame_id` 的 `left|right|body|head_target/twist/stamped`（`geometry_msgs/TwistStamped`，回调内经 TF 旋到 base）。
