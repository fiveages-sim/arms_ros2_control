# Arms ROS2 Control

This repository contains the ros2-control files for manipulators and robotic arms. It provides controllers and hardware
interfaces for various robotic manipulators in ROS2 environment.

## Table of Contents

- [Project Structure](#project-structure)
- [Dependencies](#dependencies)
- [Supported Robots](#supported-robots)
- [Tested Environments](#tested-environments)
- [Quick Start](#quick-start)
- [Components](#components)
- [Configuration](#configuration)
- [COMPLIANCE Force/Position Hybrid Control](#compliance-forceposition-hybrid-control)
- [Development](#development)
- [Troubleshooting](#troubleshooting)
- [License](#license)

## Project Structure

The project is organized as follows:

```
arms_ros2_control/
├── controller/                    # Controller implementations
│   ├── ocs2_arm_controller/      # OCS2-based arm controller
│   ├── ocs2_wbc_controller/      # OCS2 wheel-humanoid whole-body controller
│   └── adaptive_gripper_controller/ # Adaptive gripper controller
├── libraries/
│   └── ocs2_humanoid/            # ocs2_wheel_humanoid (+ ROS wrappers)
├── hardwares/                    # Hardware interface implementations
│   ├── motrix_ros2_control/      # In-process MotrixSim hardware interface
│   ├── topic_based_ros2_control/ # Topic-based hardware interface
│   └── unitree_ros2_control/    # Unitree robot hardware interface
├── command/                      # Command input implementations
│   ├── arms_ros2_control_msgs/  # Control input message definitions
│   ├── arms_rviz_control_plugin/ # RViz control plugin
│   ├── arms_target_manager/     # Target management system
│   └── arms_teleop/             # Unified teleoperation (joystick / keyboard / foot pedal)
└── README.md
```

## Dependencies

This package depends on:

- [`robot_descriptions`](https://github.com/fiveages-sim/robot_descriptions) - Robot description files (URDF, XACRO)
- [`ocs2_ros2`](https://github.com/legubiao/ocs2_ros2) - OCS2 ROS2 integration (required by `ocs2_arm_controller`)

**Package Placement**: Both `robot_descriptions` and `ocs2_ros2` should be placed in the `src` directory of your ROS2
workspace alongside `arms_ros2_control`:

```
ros2_ws/
├── src/
│   ├── robot_descriptions/        # Robot description files
│   ├── ocs2_ros2/                # OCS2 ROS2 integration
│   └── arms_ros2_control/        # This package
├── install/
└── log/
```

## Tested Environments

This package has been tested and verified to work with the following ROS2 distributions:

- **ROS2 Jazzy** (Ubuntu 24.04)

## Quick Start

<details>
<summary><strong>📥 Git Clone Project & Dependencies</strong></summary>

To get this project and its dependencies, clone the following repositories into your ROS2 workspace:

```bash
# Navigate to your ROS2 workspace
cd ~/ros2_ws/src

git clone https://github.com/fiveages-sim/arms_ros2_control
git clone https://github.com/fiveages-sim/robot_descriptions
git clone https://github.com/legubiao/ocs2_ros2

# Initialize required submodules in robot_descriptions
cd robot_descriptions
git submodule update --init common manipulator/Dobot

# Install dependencies using rosdep
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

**Note**:
- The `rosdep install` command will automatically install all required system dependencies

</details>

<details>
<summary><strong>🔧 Verify OCS2 Setup (Optional)</strong></summary>

If you're new to OCS2, please verify that your OCS2 environment is properly configured by running one of the mobile manipulator demos:

```bash
# Initialize ocs2 robotic assets submodule
cd ~/ros2_ws/src/ocs2_ros2
git submodule update --init submodules/ocs2_robotic_assets

# Build the mobile manipulator package
cd ~/ros2_ws
colcon build --packages-up-to ocs2_mobile_manipulator_ros --symlink-install

# Try one of the available demos:
source ~/ros2_ws/install/setup.bash

# Franka Panda
ros2 launch ocs2_mobile_manipulator_ros franka.launch.py

# Or Mabi-Mobile
ros2 launch ocs2_mobile_manipulator_ros manipulator_mabi_mobile.launch.py
```

If any of these demos run successfully, your OCS2 environment is properly configured. See the [ocs2_mobile_manipulator_ros README](https://github.com/legubiao/ocs2_ros2/tree/ros2/basic%20examples/ocs2_mobile_manipulator_ros) for more available demos.

![ocs2_franka](.images/ocs2_franka.png)

</details>

### 1. Build the Package

```bash
cd ~/ros2_ws
colcon build --packages-up-to ocs2_arm_controller cr5_description arms_teleop adaptive_gripper_controller --symlink-install
```

### 2. Launch with Mock Hardware

* OCS2 Arm Controller
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch ocs2_arm_controller demo.launch.py type:=AG2F90-C
  ```

> **Interactive Control:**
> - Press the button to switch between OCS2 Controller FSM and toggle gripper.
> - In RViz, drag the interactive markers to set target positions, then right-click to send trajectory commands
>
> ![ocs2_dobot](.images/ocs2%20dobot.png)

### 3. Launch with Gazebo Simulation

* Install Gazebo Harmonic
    ```bash
    sudo apt-get install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
    ```

#### Launch controller:
Here I used Agibot G1 as an example for other robots.
* Compile robot descriptions
  ```bash
  cd ~/ros2_ws
  colcon build --packages-up-to agibot_g1_description --symlink-install
  ```
* You can use `world` to choose the gazebo worlds
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch ocs2_arm_controller demo.launch.py robot:=agibot_g1 hardware:=gz world:=warehouse
  ```
  ![ocs2_dobot_gazebo](.images/ocs2%20agibot.png)

### 4. Launch with Isaac Sim Simulation

* Compile the enhanced topic_based_ros2_control package
  ```bash
  cd ~/ros2_ws
  colcon build --packages-up-to topic_based_ros2_control --symlink-install
  ```
* Launch controller (Launch Isaac Sim before this step)
  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch ocs2_arm_controller demo.launch.py hardware:=isaac type:=AG2F90-C
  ```
  ![ocs2_isaac](.images/ocs2%20isaac.png)

## Components

### Controllers

#### OCS2 Arm Controller

The `ocs2_arm_controller` provides MPC-based control for robotic arms using the OCS2 framework.

**Features:**

- Model Predictive Control (MPC) for trajectory tracking
- Real-time optimization
- Support for various robot configurations
- **COMPLIANCE** FSM state (`fsm_command = 5`): force/position hybrid control for the 14 arm joints
  (see [COMPLIANCE Force/Position Hybrid Control](#compliance-forceposition-hybrid-control))

#### OCS2 WBC Controller

The `ocs2_wbc_controller` provides whole-body MPC for wheel-based dual-arm platforms via `ocs2_wheel_humanoid`.

**Features:**

- Dual-arm EE tracking with torso constraints and runtime `HumanoidMode` switching
- Diff-drive and omni / holonomic mobile base (`manipulatorModelType` 1 / 4)
- **COMPLIANCE** FSM state (`fsm_command = 5`) driving all 20 joints, with waist and both arms
  coordinated by a single QP (see [COMPLIANCE Force/Position Hybrid Control](#compliance-forceposition-hybrid-control))

#### Adaptive Gripper Controller

The `adaptive_gripper_controller` provides basic gripper control functionality with position reading and output capabilities.

**Features:**

- Position reading from hardware interface
- Position command output to hardware interface
- Basic gripper position control
- Easy to understand and extend

### Hardware Interfaces

#### Topic-based Hardware Interface

The `topic_based_ros2_control` package provides a generic hardware interface that communicates via ROS2 topics. Origin version could be found at [topic based ros2 control](https://github.com/PickNikRobotics/topic_based_ros2_control).

**Features:**

- Generic interface for any hardware
- Topic-based communication
- Easy integration with custom hardware

#### MotrixSim Hardware Interface

The [`motrix_ros2_control`](https://github.com/fiveages-sim/motrix-ros2-control) submodule provides an in-process `ros2_control` `SystemInterface` plugin (`motrix_ros2_control/MotrixSystem`), `MotrixControlManager` C ABI/ctypes host, and `motrix_emit_control` config generator for MotrixSim.

**Features:**

- Zero-copy `float64` joint buffer binding (lock-free, allocation-free `read()`/`write()`)
- In-process `ControllerManager` + `/clock` publisher + host `robot_state_publisher` / `arms_target_manager` companions

#### Unitree Hardware Interface

The `unitree_ros2_control` package provides hardware interface for Unitree robots based on unitree_sdk2.

**Features:**

- Support for Unitree G1 and other sdk2-compatible robots
- Mujoco simulation integration
- Real robot support

### Command Input Systems

#### Arms RViz Control Plugin

The `arms_rviz_control_plugin` provides an intelligent RViz plugin that combines control for both OCS2 Arm Controller and Adaptive Gripper Controller.

**Features:**

- **OCS2 Arm Controller Control:**
  - Smart FSM state display and switching
  - Dynamic button control showing only available state transitions
  - Proper state transition following OCS2 Arm Controller FSM rules
  - HOLD initial state with proper state flow
  - Pose switching functionality in HOME state
- **Gripper Controller Control:**
  - Left and right gripper control buttons
  - Real-time gripper state display
  - Single/dual arm gripper support
  - Automatic controller detection and UI adaptation

#### Arms Target Manager

The `arms_target_manager` provides 3D interactive markers for setting robotic arm end-effector target poses.

**Features:**

- 3D interactive markers in RViz
- Single/dual arm support
- VR Teleop Support
- Joystick / Keyboard / Foot-pedal Teleop Support

#### Arms Teleop

The `arms_teleop` package provides unified teleoperation capabilities for robotic arms (also available from the `quick_start.sh` auxiliary menu).

**Features:**

- Joystick-based control
- Keyboard-based control
- USB foot-pedal control (`teleop/controller_state`, namespaced)
- Unified interface for different input methods

## Configuration

### Robot Configuration

Robot-specific configurations are stored in the `robot_descriptions` package. Each robot has its own description package
with:

- URDF/XACRO files
- Configuration files
- Mesh files

### Controller Configuration

Controller configurations are stored in the respective controller packages:

- `ocs2_arm_controller/config/` - OCS2 controller configurations
- Hardware-specific configurations in hardware interface packages

## COMPLIANCE Force/Position Hybrid Control

[控制逻辑、参数设置和调试效果（中文）](libraries/arms_controller_common/README.md#compliance-力位混合控制与调参)

`COMPLIANCE` is an FSM state (`fsm_command = 5`) that lets an arm hold a commanded force along the
task-space axes you select while still tracking position on the others. It targets contact tasks —
surface following, wiping, pushing a door, peg insertion — where pure position control either loses
contact or fights the environment.

![FSM](.images/ocs2%20dobot.png)

### Why the implementation is shared

The control law, the safety guards and the path replay live in
`libraries/arms_controller_common/FSM/StateCompliance.{h,cpp}` and are used by **both** controllers
instead of being duplicated per deployment:

| Controller | Joints driven | Difference |
|---|---|---|
| `ocs2_arm_controller` (split) | 14 — `left_joint1..7`, `right_joint1..7` | no waist; the waist channel is inert |
| `ocs2_wbc_controller` (full body) | 20 — `body_joint1..4` + 14 arms + `head_joint1..2` | waist/head are real joints of the same model |

Duplicating ~5k lines of control law across two joint layouts guarantees that a later fix lands in
one mode and silently misses the other. So the state is shared and each controller injects its
layout through `StateCompliance::setJointLayout(joint_names, arm_offset, waist_index)`.
`ocs2_wbc_controller` additionally hands over a Pinocchio model built over all 20 joints, so FK and
Jacobians agree with the measured pose; `ocs2_arm_controller` runs the same code with
`waist_index = -1`.

### State machine integration

- `5` = `COMPLIANCE`. Transitions are validated in
  `arms_controller_common/utils/FSMStateTransitionValidator.h`.
- `enter()` resets `force_disp` / `force_vdisp`, latches `hold_positions_`, syncs auxiliary joints
  and seeds the initial FK target. **Re-enter the state** (`2` then `5`) between experiments —
  `force_disp` is deliberately *not* reset when `force_setpoint` changes.
- `run()` refreshes `compliance_*` parameters only when they actually changed, so re-parsing YAML
  never sits on the RT path.
- The state publishes its own FT telemetry; the controllers keep the same FT pipeline alive in every
  other state so the sensor stream never breaks during a transition.

### Interfaces

| Interface | Kind | Name | Use it when |
|---|---|---|---|
| Target streaming | Topic | `left_target` / `right_target` (+ `_stamped`) | continuous teleop-style target updates |
| Path replay | Topic | `<arm>_compliance_path` (`CompliancePath`) | fire-and-forget streaming, no receipt needed |
| Path settings | Service | `compliance_path_settings` (`SetCompliancePathSettings`) | store controller-side defaults once |
| Path execution | Action | `compliance_send_path` (`ExecuteCompliancePath`) | you need progress, cancellation, or a distinct outcome |
| Surface tracking | Service | `set_surface_tracking` (`SetSurfaceTracking`) | follow an unknown surface normal with a bounded bias angle |
| Surface-alignment frames | Parameter | `compliance_control_frame_left` / `compliance_control_frame_right` | per-arm alignment frame (default `ee` = each arm's model EE frame), `base`, or a TF frame selectable in the panel; legacy `compliance_control_frame` still acts as fallback; force/position axes stay in the base frame |
| Alignment hint | Topic | `<arm>_align_cmd` | feed a target normal directly |
| Status | Topic | `compliance_force_status` (`ComplianceForceStatus`) | per-axis debug telemetry (~20 Hz) |
| Preview | Topic | `/compliance_path_markers` | preview the planned path in RViz |

Path execution is an **Action**, not a service: a path can run for minutes, must report progress,
must be cancellable, and has three distinct endings (completed / aborted by a safety layer /
preempted by a new goal). All three entry points share one planner and one validation path
(`StateCompliance::onPathMessage`), so they behave identically.

`CompliancePath` accepts straight segments and circular arcs (`kinds` + `via`), an optional corner
`blend_radius` for tangential transitions, and `speed` / `accel` / `lat_accel` / `duration` /
`loops` / `closed`. Fields left at `0` fall back to the values stored by `compliance_path_settings`.

### Inverse kinematics: DLS vs QP

`compliance_hybrid_inverse_method` selects `DLS` or `QP`:

- **DLS** — cheap, and adequate when the arm is well conditioned.
- **QP** — solves the same task while bounding joint and waist motion. Near full extension the
  Jacobian is ill-conditioned (`σmax/σmin` grows sharply); plain DLS then leaks force-axis velocity
  into the other task directions, which shows up as the arm sliding sideways while you push. The QP
  keeps force-axis tracking and lets the waist absorb the residual. Requesting any waist motion
  forces `QP` regardless of this parameter.

### Safety layers

Each layer exists because of a specific failure mode observed on hardware:

| Layer | Failure it prevents |
|---|---|
| Position servo guard (`PositionServoGuard.h`) | a position servo lags; commanding ahead of the measurement overshoots and rings. `K_eff` is bounded by `min(K/(1+D), 2π·bw·ratio, 0.5/(delay+filter_delay))` and per-cycle increments are clamped to a lead budget (`commandLeadScale`) |
| Contact gate (soft landing) | in free space `f_err` is large but nothing resists motion, so the admittance integrator winds up and overshoots on first contact. The gate only lets it charge once contact is detected |
| Stall guard | if the arm cannot move (blocked, at a limit) while the error persists, the integrator keeps charging and jumps on release. Detected as "velocity commanded, displacement ≈ 0" → velocity zeroed |
| Force-axis travel limits | `force_disp` is an integral; a sustained error walks it out of any useful range. Per-cycle displacement is clipped at `±compliance_hybrid_force_xmax_lin` / `_ang` |
| Command lead guard | task-space lead per force axis is capped, with a joint-space fallback in `guardPositionCommands()` |
| Workspace guard | `checkMeasuredWorkspace()` compares the measured pose against the reference captured when the axis was enabled and stops the state on violation |
| `force_setpoint` validation | out-of-range setpoints are rejected before they reach state |
| Self-collision | the same `collisionLinkPairs` as MOVEJ, applied as an inverse-kinematics constraint via `bindComplianceCollision` |
| Payload identification | FT gravity/offset residual biases `f_err`; identifying the mounted tool load removes the bias |

> Guard layers are independent. Disabling one (for example the stall guard) does **not** disable the
> others, so a force axis that refuses to move can still be limited by travel limits or the lead
> guard.

### RViz UI

- `arms_rviz_control_plugin/ComplianceForcePanel` — force parameters, zero-force calibration and a
  path-planning tab (line / arc, foot points, corner blending, preview and dispatch).
- `arms_rviz_control_plugin/PayloadIdentificationPanel` — guided tool-load identification.
- `OCS2FSMPanel` gains COMPLIANCE handling (state display and transition buttons).

### Tooling

- `controller/ocs2_arm_controller/scripts/identify_payload.py` — plan / validate / execute a
  payload-identification motion, then fit the tool load from recorded wrenches.
- `controller/ocs2_arm_controller/scripts/payload_motion.py` — drive the motion only, without fitting.
- `libraries/arms_controller_common/bench/bench_collision_solve.cpp` — collision-constraint budget
  benchmark.
- `controller/ocs2_arm_controller/test/test_force_admittance.cpp` — unit tests for the admittance law.

### Parameters

All tunables are `compliance_*` ROS parameters, loaded from the robot description YAML and declared
if missing. The ones that matter most in practice:

| Parameter | Meaning |
|---|---|
| `compliance_task_selection` | 6 values, `1` = position-controlled axis, `0` = force-controlled. Defaults to `[1,0,0,0,0,0]`, i.e. force along X |
| `compliance_hybrid_inverse_method` | `DLS` or `QP` |
| `compliance_servo_bandwidth_hz`, `_ratio` | outer-loop bandwidth and the fraction of it the guard may use |
| `compliance_hybrid_force_xmax_lin` / `_ang` | force-axis travel budget (m / rad) |
| `compliance_hybrid_force_ki`, `_ki_max`, `_ki_leak`, `_deadband` | admittance integrator shape |
| `compliance_waist_mode`, `compliance_waist_cond_max`, `compliance_waist_comfort` | waist engage/release gating (full body only) |

The complete parameter table, the CLI walkthrough, the surface-tracking and payload-identification
recipes and the diagnostic log format are documented in
[`controller/ocs2_arm_controller/COMPLIANCE.md`](controller/ocs2_arm_controller/COMPLIANCE.md).
The RViz panel reference is in
[`command/arms_rviz_control_plugin/README.md`](command/arms_rviz_control_plugin/README.md).

## Development

### Adding a New Robot

1. Add robot description to `robot_descriptions/manipulator/`
2. Create configuration files in the appropriate controller package
3. Update launch files to include the new robot
4. Test with both mock and simulator hardware before move to real robot

### Adding a New Controller

1. Create a new package in the `controller/` directory
2. Implement the controller interface
3. Add configuration and launch files
4. Update this README with usage instructions

## Troubleshooting

### Common Issues

1. **Build Errors**: Ensure all dependencies are installed and built
2. **Launch Errors**: Check that robot descriptions are properly installed
3. **Hardware Connection**: Verify hardware interface configuration

### Getting Help

- Check the individual package README files for specific instructions
- Review the `ocs2_ros2` documentation for OCS2-specific issues
- Check the `robot_descriptions` package for robot-specific configurations

## License

This package is licensed under the Apache License 2.0. See the [LICENSE](LICENSE) file for details.