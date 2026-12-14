# Adaptive Gripper Controller

English | [中文](README_zh.md)

## 1. Overview

`adaptive_gripper_controller` is a `ros2_control` position-based gripper controller. It provides three independent control channels (direct position, binary switch, and percent), automatically infers joint limits and open/close directions from `/robot_description`, and runs an effort- and stall-gated adaptive soft-stop state machine during closing motions to avoid rigid impacts or excessive squeezing.

---

## 2. Building

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select adaptive_gripper_controller
```

---

## 3. Configuration Parameters

Plugin type: `adaptive_gripper_controller/AdaptiveGripperController`.

`update_rate`, `command_interfaces`, and `state_interfaces` are handled by `controller_manager` / `ControllerInterface` at load time (**Startup only**). This controller declares a single `joint` (not a `joints` list). No `add_on_set_parameters_callback` is registered, and parameters are not re-read at runtime; unload and reload the controller to apply parameter changes.

Declare parameters under the controller's `ros__parameters`:

| Parameter | Type | Default | Bounds | When | Description |
|---|---|---|---|---|---|
| `joint` | string | `"gripper_joint"` | — | Startup only | Name of the controlled gripper joint |
| `use_effort_interface` | bool | `true` | — | Startup only | Whether to claim the `{joint}/effort` state interface for force feedback |
| `force_threshold` | double | `0.1` | `>= 0.0` | Startup only | Force/torque threshold to trigger soft-stop (hardware-defined units) |
| `force_feedback_ratio` | double | `0.5` | `[0.0, 1.0]` | Startup only | Fraction of remaining stroke to advance past the current position upon trigger (`0.0` = stop immediately at current position, `1.0` = continue to original target) |
| `force_debounce_delay` | double | `0.06` | `>= 0.0` | Startup only | Startup grace window after a new closing command (s) to ignore initial acceleration impulses |
| `force_sustain_duration` | double | `0.04` | `>= 0.0` | Startup only | Minimum continuous duration (s) that effort and stall conditions must hold |
| `stall_velocity_threshold` | double | `0.015` | `<= 0.0` disables | Startup only | Closing-direction velocity stall threshold (`m/s` or `rad/s`); contact stall requires `closing_vel <= stall_velocity_threshold` |
| `require_closing_effort_sign` | bool | `false` | — | Startup only | If `true`, only effort aligned with the closing direction triggers soft-stop (recommended in simulation); if `false`, `abs(effort)` is used for unsigned real-hardware current/force feedback |

### 3.1 Configuration Example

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

## 4. Hardware Interfaces

### 4.1 Command Interfaces (Required)

| Interface | Description |
|---|---|
| `{joint}/position` | Joint position command output |

### 4.2 State Interfaces

| Interface | Required | Description |
|---|---|---|
| `{joint}/position` | Yes | Measured joint position feedback |
| `{joint}/effort` | No (controlled by `use_effort_interface`) | Measured joint effort/torque for soft-stop detection; required at activation when `use_effort_interface: true` |

---

## 5. Topic Interfaces

All subscriptions use **relative topic names** (without a leading `/`), so they automatically honor the node or `controller_manager` namespace for multi-robot isolation.

If multiple channels receive pending commands within the same `update()` tick, they are consumed in the following priority order:

```text
{joint}/position_command  <  {controller}/target_command  <  {controller}/target_percent
```

Later channels override earlier ones in the same tick (`target_percent` wins if all arrive together). All control commands are ignored with a warning until `/robot_description` limits have been initialized.

### 5.1 Channel 1: Direct Position Control

- **Topic:** `{joint}/position_command`
- **Message type:** `std_msgs/Float64`
- **Force feedback:** Disabled (pure position control; resets soft-stop tracking)
- **Input handling:** Ignores `NaN` / `Inf`, and clamps values to `[joint_lower_limit, joint_upper_limit]`.

```bash
ros2 topic pub --once /left_gripper_joint/position_command std_msgs/msg/Float64 "data: 0.05"
```

### 5.2 Channel 2: Switch Control

- **Topic:** `{controller}/target_command`
- **Message type:** `std_msgs/Int32`
- **Force feedback:** Enabled on close (`0`); disabled on open (`1`)
- **Input handling:** Accepts only `0` (move to `closed_position`) or `1` (move to `open_position`); other values are ignored.

```bash
# Close gripper (with force feedback)
ros2 topic pub --once /left_gripper_controller/target_command std_msgs/msg/Int32 "data: 0"

# Open gripper
ros2 topic pub --once /left_gripper_controller/target_command std_msgs/msg/Int32 "data: 1"
```

### 5.3 Channel 3: Percent Control

- **Topic:** `{controller}/target_percent`
- **Message type:** `std_msgs/Float64` (`0.0` = `closed_position`, `1.0` = `open_position`)
- **Force feedback:** Automatically enabled or disabled based on motion direction
- **Input handling:** Ignores `NaN` / `Inf`, and clamps out-of-range values to `[0.0, 1.0]` with a warning.

After mapping the percentage linearly to the joint range, the controller checks the motion direction using `closing_sign` (whether increasing joint values correspond to closing):
- `(new_target - current_position) * closing_sign > 1e-6`: **closing**, soft-stop/force feedback enabled;
- Otherwise: **opening or stationary**, force feedback disabled.

```bash
# Open to 60%
ros2 topic pub --once /left_gripper_controller/target_percent std_msgs/msg/Float64 "data: 0.6"

# Fully close (closing force feedback enabled)
ros2 topic pub --once /left_gripper_controller/target_percent std_msgs/msg/Float64 "data: 0.0"
```

---

## 6. Internal Mechanisms

### 6.1 Lock-Free Cross-Thread Command Inbox

In `ros2_control`, topic callbacks execute on the ROS executor thread while `update()` runs on the real-time (RT) thread. To avoid blocking the RT thread with mutexes while keeping state updates race-free:
- Subscription callbacks only validate/clamp incoming values and write them to per-channel atomic inbox slots using `memory_order_release`:
  - `pending_direct_position_` (sentinel `quiet_NaN` = empty)
  - `pending_target_switch_` (sentinel `-1` = empty)
  - `pending_percent_command_` (sentinel `-1.0` = empty)
- At the start of each `update()` cycle, the RT thread atomically consumes and clears all three slots via `atomic::exchange(..., memory_order_acquire)`, keeping `target_position_`, `direct_position_mode_`, `gripper_target_`, and soft-stop timers exclusively owned by `update()`.

### 6.2 Activation and Current-Position Hold

During `on_activate`:
1. Resets closing/soft-stop tracking state and clears any stale pending commands in the atomic inbox;
2. Reads the measured joint position from the position state interface (activation fails if unavailable or non-finite);
3. Initializes `target_position_` and `prev_position_` to the measured current position and immediately writes `target_position_` to the position command interface.

This prevents the gripper from snapping to a default value (such as `0.0`) upon activation before any user command arrives.

### 6.3 Automatic URDF Parsing and Open/Close Limit Detection

The controller subscribes to `robot_description` with `KeepLast(1)` + `transient_local` QoS and parses it once (setting the atomic flag `limits_initialized_`, after which subsequent republished descriptions are ignored to keep bounds immutable for RT reads):

1. **Joint limits:** Extracts `<limit lower="..." upper="..."/>` inside `<joint name="{joint}"> ... </joint>` and normalizes bounds via `std::minmax` into `[joint_lower_limit_, joint_upper_limit_]`.
2. **Initial position:** Scans `<ros2_control> ... </ros2_control>` sections for `{joint}` and reads `<state_interface name="position"><param name="initial_value">`. Defaults to `0.0` if omitted.
3. **Closed vs. open endpoints:** Compares distances from `initial_value` to both limits:
   - The limit **closer** to `initial_value` is assigned to `closed_position_`;
   - The opposite limit is assigned to `open_position_`;
   - If equidistant (for example symmetric limits around `0.0`), the lower limit defaults to `closed_position_` and the upper limit to `open_position_`.

This automatically supports grippers with inverted joint sign conventions and defines the closing direction sign:

```text
closing_sign = (closed_position_ > open_position_) ? +1.0 : -1.0
```

### 6.4 Soft-Stop / Force-Feedback State Machine

A naive single-frame check (`|effort| > force_threshold`) easily false-triggers on stiff gripper actuators due to:
1. Stale effort values on the exact tick a new closing command arrives (residual force from releasing an object or hitting the open stop);
2. Startup acceleration impulses when a high-kp position controller steps into free space;
3. Reverse/opening forces counted when taking absolute effort values.

On every non-command tick while active prerequisites hold (not direct-position mode, `use_effort_interface: true` with effort interface bound, closing direction `gripper_target_ == 0`, and not yet triggered), the soft-stop state machine requires **all 5** conditions to hold simultaneously before accumulating trigger duration:

1. **Skip command-arrival tick:** The `update()` tick that consumes a new command only resets state and sets the new target without evaluating force feedback;
2. **Debounce grace period elapsed:** `closing_elapsed_sec_ >= force_debounce_delay_`;
3. **Closing stroke remaining:** `remaining_to_target = (target_position_ - current_position) * closing_sign > 1e-4`;
4. **Effective closing effort above threshold:**
   - When `require_closing_effort_sign: true`: `effective_effort = current_effort * closing_sign > force_threshold_` (ignores reverse effort);
   - When `require_closing_effort_sign: false`: `effective_effort = |current_effort| > force_threshold_` (compatible with real hardware reporting unsigned current/force);
5. **Velocity stall detected:** If `stall_velocity_threshold_ > 0`, closing velocity `closing_vel = (current_position - prev_position_) * closing_sign / dt <= stall_velocity_threshold_` (set `<= 0` to disable velocity gating).

Once all conditions remain continuously true for `force_sustain_sec_ >= force_sustain_duration_`, soft-stop latches (`force_threshold_triggered_ = true`, preventing re-triggers within the same closing command) and updates the target position:

```text
new_target = current_position + (original_target - current_position) * force_feedback_ratio_
```

- `force_feedback_ratio = 0.0`: Stops immediately at the current contact position (minimum squeeze)
- `force_feedback_ratio = 1.0`: Continues to the original target
- `force_feedback_ratio = 0.1 ~ 0.5`: Advances slightly past contact for firm grasp without rigid interpenetration

If any condition fails before `force_sustain_duration_` elapses, `force_sustain_sec_` resets to zero. Switching to an opening motion or direct-position mode resets both `closing_elapsed_sec_` and `force_sustain_sec_`.

---

## 7. Default Soft-Stop Injection in Simulation (Isaac Sim / MotrixSim)

To prevent stiff gripper interpenetration and sticking in simulation even when a robot YAML omits force-feedback settings, `FaSim-Isaac` (`emit_control.py`) and `fasim-motrix` (`ros2.py`) automatically inject soft-stop defaults when loading `ros2_control` configs:

- **Condition:** The controller type ends with `AdaptiveGripperController`, its joint declares `<state_interface name="effort"/>` in the simulation URDF `<ros2_control>` block, and the YAML does **not** already specify `force_threshold` or `force_feedback_ratio`.
- **Injected defaults:**
  - `use_effort_interface: true`
  - `force_threshold: 20.0`
  - `force_feedback_ratio: 0.1`
  - `require_closing_effort_sign: true`
- **Environment overrides:**
  - `FASIM_GRIPPER_SOFT_STOP`: Set to `0` / `false` / `no` / `off` to disable automatic injection (default `"1"`);
  - `FASIM_GRIPPER_FORCE_THRESHOLD`: Override the default force threshold (`20.0`);
  - `FASIM_GRIPPER_FORCE_FEEDBACK_RATIO`: Override the default feedback ratio (`0.1`, clamped to `[0.0, 1.0]`).

If the robot YAML already sets `force_threshold` or `force_feedback_ratio`, the simulation launchers preserve the user configuration untouched.

---

## 8. Topic Summary

Assuming controller name `left_gripper_controller` and joint name `left_gripper_joint` (global namespace):

| Topic | Message Type | Direction | Description |
|---|---|---|---|
| `/left_gripper_joint/position_command` | `Float64` | Subscribe | Direct position control (no force feedback) |
| `/left_gripper_controller/target_command` | `Int32` | Subscribe | Switch control (`0`=close with force feedback, `1`=open) |
| `/left_gripper_controller/target_percent` | `Float64` | Subscribe | Percent control (`0.0`~`1.0`, auto force feedback on close) |
| `/robot_description` | `String` | Subscribe | Auto-parse joint limits and `initial_value` |

---

## 9. Demo Launch

Run a standalone gripper demo using [demo.launch.py](launch/demo.launch.py):

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch adaptive_gripper_controller demo.launch.py
```

Launch arguments:

| Argument | Default | Description |
|---|---|---|
| `gripper` | `changingtek` | Gripper description package prefix (`{gripper}_description`) |
| `type` | `AG2F90-C` | Gripper variant passed to `xacro` (empty string omits `type`) |
| `hardware` | `mock_components` | Hardware backend (`mock_components`, `gz`, `isaac`, or `real`) |
| `use_rviz` | `true` | Whether to launch `rviz2` with `config/demo.rviz` |

---

## 10. Debugging Commands

```bash
# Check loaded controllers and lifecycle states
ros2 control list_controllers

# Verify hardware command/state interfaces (including effort)
ros2 control list_hardware_interfaces

# Inspect joint positions and efforts
ros2 topic echo /joint_states

# Monitor controller logs including soft-stop triggers
ros2 topic echo /rosout | grep -E "gripper|Force threshold"
```

---

## 11. Troubleshooting

| Symptom | Possible Cause | Resolution |
|---|---|---|
| Commands ignored with `Joint limits not initialized yet` | `/robot_description` not published yet, or joint `<limit>` missing | Ensure robot description publisher is active and `joint` matches the URDF |
| Soft-stop triggers prematurely in free air | Startup high-kp effort spike or unsigned reverse effort | Keep/increase `force_debounce_delay` (e.g. `0.06`~`0.1`), ensure `stall_velocity_threshold > 0` and `force_sustain_duration > 0`, and enable `require_closing_effort_sign: true` in simulation |
| Force feedback never triggers | `use_effort_interface: false`, `force_threshold` too high, or signed effort opposite to `closing_sign` | Check `ros2 control list_hardware_interfaces`; set `require_closing_effort_sign: false` for unsigned real-hardware current feedback |
| Gripper stops lightly without holding firmly | `force_feedback_ratio` or `force_threshold` too low | Increase `force_threshold` or `force_feedback_ratio`, or use `{joint}/position_command` |
| Activation fails with `Effort interface was requested but not found` | `use_effort_interface: true` without `{joint}/effort` exported by hardware | Add `<state_interface name="effort"/>` in URDF `<ros2_control>` or set `use_effort_interface: false` |
| Activation fails to find position interfaces | `joint` parameter mismatch with URDF | Match controller YAML `joint` name to the URDF `<joint name="...">` |

---

## 12. License

Apache License 2.0
