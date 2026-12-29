import os
import sys
import tempfile
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from robot_common_launch import (
    create_launch_mode_arguments,
    create_platform_launch_arguments,
    create_robot_profile_launch_arguments,
    extract_info_file_name_from_config,
    get_robot_package_path,
    parse_task_info,
    prepare_arms_target_manager_parameters,
)

_launch_dir = os.path.dirname(os.path.abspath(__file__))
if _launch_dir not in sys.path:
    sys.path.insert(0, _launch_dir)
import _ocs2_launch_common as ocs2_common


def launch_setup(context, *args, **kwargs):
    ctx = ocs2_common.build_ocs2_control_context(context)

    planning_robot_name = ocs2_common.resolve_planning_robot_name_from_config(
        ctx.config,
        "ocs2_wbc_controller",
        ctx.robot_name,
        ctx.robot_variant,
        ctx.robot_arms,
    )

    wbc_available = False
    wbc_controller_type = ""
    if ctx.config:
        try:
            cm_params = ctx.config.get("controller_manager", {}).get("ros__parameters", {})
            wbc_controller_cfg = cm_params.get("ocs2_wbc_controller", {})
            wbc_controller_type = wbc_controller_cfg.get("type", "")
            wbc_available = wbc_controller_type == "ocs2_wbc_controller/Ocs2WbcController"
        except Exception as exc:
            print(f"[WARN] Failed to parse ocs2_wbc_controller.type from config: {exc}")

    planning_urdf_params = ocs2_common.validate_planning_urdf(
        planning_robot_name,
        ctx.launch_configurations,
        ctx.hardware,
        ctx.profile_path or None,
        planning_scope="full",
    )
    if planning_urdf_params is None:
        return []

    info_file_name = extract_info_file_name_from_config(ctx.config, launch_mode="full_body")
    task_robot_name = planning_robot_name
    robot_pkg_path = get_robot_package_path(task_robot_name)
    if robot_pkg_path is None:
        print(f"[ERROR] Cannot find robot package path for '{task_robot_name}'")
        return []

    task_file_path = os.path.join(robot_pkg_path, "config", "ocs2", f"{info_file_name}.info")
    model_arg = context.launch_configurations.get("sim_base_model", "auto").strip()
    resolved_model = _resolve_sim_base_model(task_file_path) if model_arg == "auto" else model_arg
    resolved_base_frame = _resolve_base_frame(task_file_path)

    wbc_params = ctx.config.get("ocs2_wbc_controller", {}).get("ros__parameters", {})
    chassis_odom_topic = context.launch_configurations.get(
        "chassis_odom_topic", ""
    ).strip() or str(wbc_params.get("odom_topic") or "/chassis/v1/odometry")
    chassis_bridge_arg = (
        context.launch_configurations.get("chassis_bridge", "auto").strip().lower()
    )
    chassis_bridge_active = False
    if wbc_available and resolved_model is not None:
        if chassis_bridge_arg in ("true", "1", "yes"):
            chassis_bridge_active = True
        elif chassis_bridge_arg == "auto":
            if ctx.hardware == "real":
                chassis_bridge_active = True
            elif ctx.hardware == "mock_components":
                if _has_live_topic_publisher(context, chassis_odom_topic, timeout_sec=1.5):
                    chassis_bridge_active = True
                    print(
                        f"[INFO] chassis_bridge auto-enabled in mock_components: "
                        f"detected active publisher on {chassis_odom_topic} "
                        f"(skipping base_pose_sim)"
                    )
                elif wbc_params.get("odom_topic"):
                    print(
                        f"[WARN] chassis_bridge auto-probe found no publisher on "
                        f"{chassis_odom_topic} within 1.5s; falling back to kinematic "
                        f"base_pose_sim. Start w2_real_like_chassis_sim.launch.py first "
                        f"(or pass chassis_bridge:=true) to bridge an external chassis."
                    )
    wbc_cmd_vel_topic = context.launch_configurations.get(
        "wbc_cmd_vel_topic", "/wbc/cmd_vel"
    ).strip()
    remappings_str = f"cmd_vel:{wbc_cmd_vel_topic}" if chassis_bridge_active else ""

    main_spawner, ocs2_planning_param_file = ocs2_common.create_main_controller_spawner(
        "ocs2_wbc_controller", planning_urdf_params
    )
    controller_stack_nodes = ocs2_common.create_controller_stack_nodes(
        ctx,
        context,
        ocs2_planning_param_file=ocs2_planning_param_file,
        remappings_str=remappings_str,
    )

    enable_gripper = (
        context.launch_configurations.get("enable_gripper", "true").lower() == "true"
    )
    hand_controllers, hand_spawners = ocs2_common.setup_hand_controllers(ctx, enable_gripper)
    hand_names = [c["name"] for c in hand_controllers] if enable_gripper else []

    ft_controllers, ft_spawners = ocs2_common.setup_ft_broadcasters(ctx)

    body_spawners = []
    is_arm_controller_type = wbc_controller_type == "ocs2_arm_controller/Ocs2ArmController"
    if is_arm_controller_type:
        head_controllers, body_spawners = ocs2_common.setup_body_controllers(ctx, ["head"])
        if head_controllers:
            print(
                f"[INFO] ARM type detected in full_body: spawning head controllers "
                f"{[c['name'] for c in head_controllers]}"
            )
        else:
            print("[WARN] ARM type detected in full_body but no head controller found to spawn")

    _dual_arm, _control_base_frame, _auto_marker_frame = parse_task_info(task_file_path)
    if wbc_available:
        marker_fixed_frame = "world"
    elif _auto_marker_frame:
        marker_fixed_frame = _auto_marker_frame
    else:
        marker_fixed_frame = _control_base_frame

    arms_target_manager = None
    arms_params = prepare_arms_target_manager_parameters(
        task_file_path=task_file_path,
        config_file_path=None,
        hand_controllers=hand_names or None,
        marker_fixed_frame=marker_fixed_frame,
    )
    if arms_params and (
        context.launch_configurations.get("enable_arms_target_manager", "true").lower()
        == "true"
    ):
        arms_target_manager = Node(
            package="arms_target_manager",
            executable="arms_target_manager_node",
            name="arms_target_manager",
            output="screen",
            parameters=arms_params + [
                {"use_sim_time": ctx.use_sim_time},
                # WBC MOVEJ has no IK MoveL; keep arm markers hidden (follow actual pose).
                {"enable_movej_cartesian_markers": not wbc_available},
                # Full-body WBC capability gate; shared YAML stays false for split_body.
                {"enable_wbc_head_tracking_marker": wbc_available},
            ],
        )

    rviz_config_path = ocs2_common.resolve_rviz_config(ctx.robot_name, "fullbody.rviz")
    if is_arm_controller_type and marker_fixed_frame:
        try:
            with open(rviz_config_path, "r", encoding="utf-8") as handle:
                rviz_content = handle.read()
            patched_content = rviz_content.replace(
                "Fixed Frame: world", f"Fixed Frame: {marker_fixed_frame}"
            )
            tmp_name = f"full_body_{ctx.robot_name}_{ctx.robot_type or 'default'}_arm_fixedframe.rviz"
            tmp_rviz_config_path = os.path.join(tempfile.gettempdir(), tmp_name)
            with open(tmp_rviz_config_path, "w", encoding="utf-8") as handle:
                handle.write(patched_content)
            rviz_config_path = tmp_rviz_config_path
            print(
                f"[INFO] ARM type: RViz Fixed Frame={marker_fixed_frame}: {rviz_config_path}"
            )
        except Exception as exc:
            print(f"[WARN] Failed to patch RViz Fixed Frame for ARM type: {exc}")

    rviz_node = ocs2_common.build_rviz_node(ctx, rviz_config_path)

    # 无物理仿真下没有任何节点发布 world→base，而 WBC 只在 on_activate 里探测一次
    # （mobile_base_tf_timeout_sec），探不到就把底盘当固定基座锁死。这里补一个
    # 前置位姿/速度桥接源；必须排在 ros2_control_node 之前。
    # 固定基座机型不需要（也不应该）启动它，所以按 task.info 的底盘类型门控。
    pre_control_nodes = []
    sim_base_enabled = (
        context.launch_configurations.get("sim_base", "true").lower() == "true"
    )
    if chassis_bridge_active:
        chassis_cmd_topic = context.launch_configurations.get(
            "chassis_cmd_topic", "/cmd_vel"
        ).strip()
        world_frame = str(wbc_params.get("world_frame") or "world")
        chassis_zero_origin = (
            context.launch_configurations.get("chassis_zero_origin", "true").lower()
            == "true"
        )
        print(
            f"[INFO] chassis_bridge enabled: odom={chassis_odom_topic} -> "
            f"TF {world_frame}->odom->{resolved_base_frame} | "
            f"cmd {wbc_cmd_vel_topic} -> {chassis_cmd_topic}"
        )
        pre_control_nodes.append(
            Node(
                package="base_pose_sim",
                executable="chassis_bridge_node",
                name="chassis_bridge",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": ctx.use_sim_time,
                        "chassis_odom_topic": chassis_odom_topic,
                        "wbc_cmd_vel_topic": wbc_cmd_vel_topic,
                        "chassis_cmd_vel_topic": chassis_cmd_topic,
                        "world_frame": world_frame,
                        "odom_frame": "odom",
                        "base_frame": resolved_base_frame,
                        "zero_origin": chassis_zero_origin,
                        "publish_tf": True,
                    }
                ],
            )
        )
    elif sim_base_enabled and wbc_available and ctx.hardware == "mock_components":
        if resolved_model is None:
            print("[INFO] base_pose_sim skipped: task.info reports a fixed base")
        else:
            print(f"[INFO] base_pose_sim enabled: base_model={resolved_model} (from {model_arg})")
            pre_control_nodes.append(
                Node(
                    package="base_pose_sim",
                    executable="base_pose_sim_node",
                    name="base_pose_sim",
                    output="screen",
                    parameters=[
                        {
                            "use_sim_time": ctx.use_sim_time,
                            "base_model": resolved_model,
                            "base_frame": resolved_base_frame,
                            "publish_odom": context.launch_configurations.get(
                                "sim_base_publish_odom", "false"
                            ).lower()
                            == "true",
                        }
                    ],
                )
            )

    return ocs2_common.assemble_nodes(
        ctx,
        rviz_node=rviz_node,
        controller_stack_nodes=controller_stack_nodes,
        main_spawner=main_spawner,
        extra_spawners=hand_spawners + body_spawners + ft_spawners,
        optional_nodes=[arms_target_manager] if arms_target_manager else [],
        pre_control_nodes=pre_control_nodes,
    )


def _has_live_topic_publisher(
    context, topic: str, timeout_sec: float = 1.5
) -> bool:
    """探测外部底盘里程计话题当前是否有活跃发布者（例如 w2_real_like_chassis_sim）。"""
    normalized = topic.strip()
    if not normalized:
        return False
    if not normalized.startswith("/"):
        normalized = f"/{normalized}"
    try:
        from robot_common_launch.common.launch_utils import (
            is_rmw_zenoh,
            is_zenoh_router_running,
        )

        # Under rmw_zenoh_cpp, rmw_zenohd is spawned by controller_manager_setup
        # AFTER launch_setup returns. If no router is running yet, calling
        # get_ros_node() here would block on ZENOH_ROUTER_CHECK_ATTEMPTS (30s)
        # before rmw_zenohd can even start, and no router-backed peer can exist.
        if is_rmw_zenoh() and not is_zenoh_router_running():
            return False

        from launch_ros.ros_adapters import get_ros_node

        node = get_ros_node(context)
        deadline = time.monotonic() + timeout_sec
        while True:
            if node.count_publishers(normalized) > 0:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)
    except Exception as exc:
        print(f"[WARN] Failed to probe publishers on {normalized}: {exc}")
        return False


def _resolve_sim_base_model(task_file_path: str):
    """从 task.info 的 manipulatorModelType 推断底盘形式。

    返回 None 表示固定基座（不需要位姿仿真节点），否则返回 base_pose_sim 的
    base_model 取值。数字含义与规划侧一致：
        0 = 固定基座；1 = 差速（vx, ω）；2/3 = 浮动/全驱动浮动；4 = 全向（vx, vy, ω）
    """
    try:
        with open(task_file_path, "r", encoding="utf-8") as handle:
            for raw in handle:
                line = raw.split(";", 1)[0].strip()
                if not line.startswith("manipulatorModelType"):
                    continue
                model_type = int(line.split()[1])
                return {1: "differential", 4: "omni"}.get(model_type)
    except Exception as exc:
        print(f"[WARN] Cannot read manipulatorModelType from {task_file_path}: {exc}")
    return None


def _resolve_base_frame(task_file_path: str, default: str = "base_footprint") -> str:
    """从 task.info 的 model_information.baseFrame 读取底盘根坐标系名。"""
    try:
        with open(task_file_path, "r", encoding="utf-8") as handle:
            for raw in handle:
                line = raw.split(";", 1)[0].strip()
                if not line.startswith("baseFrame"):
                    continue
                parts = line.split(None, 1)
                if len(parts) == 2:
                    frame = parts[1].strip().strip('"').strip("'")
                    if frame:
                        return frame
    except Exception as exc:
        print(f"[WARN] Cannot read baseFrame from {task_file_path}: {exc}")
    return default


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot", default_value="cr5"),
            DeclareLaunchArgument("type", default_value=""),
            DeclareLaunchArgument("hardware", default_value="mock_components"),
            DeclareLaunchArgument("world", default_value="dart"),
            DeclareLaunchArgument("enable_arms_target_manager", default_value="true"),
            DeclareLaunchArgument("enable_gripper", default_value="true"),
            # 无物理仿真下补一条 world→base：仅 mock 后端 + WBC 时生效。
            DeclareLaunchArgument(
                "sim_base",
                default_value="true",
                description="mock 后端下用 cmd_vel 积分出底盘 TF（base_pose_sim，纯运动学）",
            ),
            DeclareLaunchArgument(
                "sim_base_model",
                default_value="auto",
                description="底盘自由度：auto（读 task.info）| omni（vx,vy,ω）| differential（vx,ω）",
            ),
            DeclareLaunchArgument(
                "sim_base_publish_odom",
                default_value="false",
                description="sim_base 额外发 world→odom(静态) + odom→base + /odom，供 nav2 使用",
            ),
            DeclareLaunchArgument(
                "chassis_bridge",
                default_value="auto",
                description=(
                    "底盘适配桥接：auto（真机+移动底盘自动启用；mock_components 检测到活跃 "
                    "chassis_odom_topic 发布者时自动启用并跳过 base_pose_sim）| true | false"
                ),
            ),
            DeclareLaunchArgument(
                "chassis_odom_topic",
                default_value="",
                description="真机底盘里程计话题（空则跟随 ocs2_wbc_controller.odom_topic，默认 /chassis/v1/odometry）",
            ),
            DeclareLaunchArgument(
                "chassis_cmd_topic",
                default_value="/cmd_vel",
                description="chassis_bridge 输出到底盘的速度话题",
            ),
            DeclareLaunchArgument(
                "wbc_cmd_vel_topic",
                default_value="/wbc/cmd_vel",
                description="启用 chassis_bridge 时 WBC 控制器 cmd_vel 重映射目标话题",
            ),
            DeclareLaunchArgument(
                "chassis_zero_origin",
                default_value="true",
                description="chassis_bridge 是否以启动首帧底盘位姿作为局部 odom 原点",
            ),
            DeclareLaunchArgument(
                "use_controller_manager_include",
                default_value="false",
                description="Fallback: use IncludeLaunchDescription for controller_manager",
            ),
            *create_launch_mode_arguments(),
        ]
        + create_platform_launch_arguments()
        + create_robot_profile_launch_arguments()
        + [OpaqueFunction(function=launch_setup)]
    )
