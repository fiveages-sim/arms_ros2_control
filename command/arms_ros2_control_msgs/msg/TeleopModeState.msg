# 事件总线遥操模式锁存（VR / 脚踏 / 外骨骼等共用）。
# 发布者：arms_target_manager 的 VR 侧；订阅者：RViz HUD、灵巧手、DualHand 等。
# 事件入口仍是 teleop/controller_state（Int32），本消息只反馈“当前处于怎样的遥操模式”。

# 控制拓扑（由 ATM 根据当前 active 控制器判定）
uint8 TOPOLOGY_UNKNOWN=0
uint8 TOPOLOGY_SPLIT_BODY=1
uint8 TOPOLOGY_FULL_BODY=2

# 摇杆平面（0=默认平面，1=备用平面）
# 手臂摇杆：PLANE_XY / PLANE_Z_YAW
# 腰部左摇杆（body_stick_plane）：0=XY，1=X_ROLL（前后 + 横滚）
# 腰部右摇杆（body_right_stick_plane）：0=Z_YAW（升降 + 偏航），1=PITCH_YAW
uint8 PLANE_XY=0
uint8 PLANE_Z_YAW=1

# 镜像处理方案（仅 mirror_movement 为 true 时有意义）
uint8 MIRROR_PROFILE_A=0
uint8 MIRROR_PROFILE_B=1

builtin_interfaces/Time stamp

bool enabled
bool update_mode
bool chassis_mode
bool yb_pause_semantics
bool left_arm_paused
bool right_arm_paused
uint8 left_stick_plane
uint8 right_stick_plane
uint8 body_stick_plane
uint8 body_right_stick_plane
bool left_gripper_percent_mode
bool right_gripper_percent_mode
bool mirror_movement
uint8 mirror_profile
uint8 topology
