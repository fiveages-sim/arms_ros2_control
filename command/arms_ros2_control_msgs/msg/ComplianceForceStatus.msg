# Live COMPLIANCE force status for RViz monitoring / tuning.
# Axes order: Fx Fy Fz Mx My Mz  (fixed per-arm task axis frame; default base / teleop frame)
# task_selection_left/right: 1 = force axis, 0 = position axis (per arm)
# The legacy task_selection field mirrors the union of both sides;
# legacy force_setpoint mirrors the left side for old consumers.
# force_measured_* and force_setpoint_* are expressed in the same task axis frame.

std_msgs/Header header

float64[6] task_selection
float64[6] force_setpoint
float64[6] task_selection_left
float64[6] task_selection_right
float64[6] force_setpoint_left
float64[6] force_setpoint_right
# Accepted target magnitudes; exceeding either limit rejects the parameter update.
float64 force_setpoint_limit
float64 torque_setpoint_limit
float64[6] force_measured_left
float64[6] force_measured_right

bool left_ft_active
bool right_ft_active
bool zero_cal_done
bool left_zero_cal_done
bool right_zero_cal_done
float64 force_feedback_sign

# Surface alignment (曲面贴合): torque-driven target-orientation bias.
# The loop turns torque error into a bounded axis-angle bias that rotates the
# TARGET orientation; position axes (S=0) track it.
# Requires rx/ry/rz to be position axes, otherwise the bias is not tracked.
# control_frame[0]=left, control_frame[1]=right: effective surface-alignment
# frame names (per-arm controlled EE frame by default, or "base"/a TF frame).
# That frame only defines the rotation axes / direction together with the
# selected force axis; the target position is unchanged and the contact point
# is not assumed or estimated.
# align_bias_left/right are axis-angle vectors in that frame; |bias| [rad] is
# the current compliant re-orientation angle the environment is asking for.
bool align_enabled
string[2] control_frame
float64 align_max
float64 align_release
float64[3] align_bias_left
float64[3] align_bias_right

# Per-arm task axis frame for force/position axes (not alignment frame).
# task_frame[0]=left, task_frame[1]=right: effective name ("base"/teleop base,
# "ee" live controlled EE frame, "surface" friction-projected force normal,
# "quat", or a TF frame). task_quat_* are the configured fixed quaternion
# [x,y,z,w] relative to base (used when task_frame=="quat").
string[2] task_frame
float64[4] task_quat_left
float64[4] task_quat_right

# Phase-identification telemetry. mode: 0=idle, 1=joint position loop,
# 2=contact chain (actual displacement -> measured wrench).
uint8 identification_mode
bool identification_active
string identification_arm
uint8 identification_axis
# Arm-local joint index used by mode 1.
uint8 identification_joint
uint8 left_joint_count
uint8 right_joint_count
# Controller kinematics groups used for payload standstill checks.
string[] left_joint_names
string[] right_joint_names
float64 identification_frequency
float64 identification_input
float64 identification_output
uint32 identification_result_sequence
uint8 identification_result_mode
string identification_result_arm
uint8 identification_result_joint
float64 identification_result_frequency
float64 identification_gain
float64 identification_phase_deg
bool identification_result_valid
string identification_message

# 连续路径（compliance_path）回放状态，每臂一条 —— 面板用它显示控制器侧的
# 真实结果（入段/回放/完成/取消/拒绝），而不是只显示"已发送"。
# path_state[0] = 左臂, path_state[1] = 右臂。
# 取值：idle / queued / playing / done / cancelled / rejected
#   playing 涵盖"入段直线 + 路径回放"两个阶段，具体在文案里说明
# path_sequence 每发生一次事件 +1；面板据此判断是否需要刷新文案。
string[2] path_state
string[2] path_message
uint32[2] path_sequence
