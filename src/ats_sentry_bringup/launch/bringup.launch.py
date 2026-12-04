import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _resolve_chassis_from_params(params_path: str, bringup_dir: str, chassis_arg: str, chassis_params_arg: str):
    chassis = (chassis_arg or "").strip().lower()
    if not chassis:
        raw = {}
        if params_path and os.path.isfile(params_path):
            with open(params_path, "r", encoding="utf-8") as handle:
                raw = yaml.safe_load(handle) or {}
        chassis = str(
            ((raw.get("chassis_profile") or {}).get("ros__parameters") or {}).get("chassis_type", "")
        ).strip().lower()
    if chassis not in ("swerve", "omni_x"):
        raise ValueError(
            f"chassis_type must be 'swerve' or 'omni_x' (configured in {params_path!r} "
            f"under chassis_profile.ros__parameters.chassis_type), got {chassis!r}"
        )
    cp_file = (chassis_params_arg or "").strip()
    if not cp_file:
        sibling = os.path.join(os.path.dirname(params_path), f"chassis_{chassis}.yaml") if params_path else ""
        cp_file = sibling if sibling and os.path.isfile(sibling) else os.path.join(
            bringup_dir, "params", f"chassis_{chassis}.yaml"
        )
    return chassis, cp_file


def _load_launch_defaults(bringup_dir, profile):
    cfg_path = os.path.join(bringup_dir, "params", "launch_defaults.yaml")
    with open(cfg_path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}
    merged = {}
    for section in ("common", "localization", "auto_mapping"):
        for k, v in (raw.get(section) or {}).items():
            merged[str(k)] = str(v)
    for k, v in ((raw.get("profiles") or {}).get(profile) or {}).items():
        merged[str(k)] = str(v)
    return merged, (raw.get("lidar_extrinsics") or {})


def generate_launch_description():
    bringup_dir = get_package_share_directory("ats_sentry_bringup")
    defaults, extrinsics = _load_launch_defaults(bringup_dir, "bringup")
    ext_chassis = extrinsics.get("chassis", {})
    ext_gimbal = extrinsics.get("gimbal", {})
    ext_omni_gimbal = extrinsics.get("omni_x_gimbal", ext_gimbal)
    serial_bringup_dir = get_package_share_directory("standard_robot_pp_ros2")
    navigation_bringup_dir = get_package_share_directory("ats_nav_bringup")
    robot_name = LaunchConfiguration("robot_name")
    chassis_type = LaunchConfiguration("chassis_type")
    chassis_params_file = LaunchConfiguration("chassis_params_file")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_identified_odometry = LaunchConfiguration("use_identified_odometry")
    params_file = LaunchConfiguration("params_file")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    rviz_force_software = LaunchConfiguration("rviz_force_software")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    launch_joy_teleop = LaunchConfiguration("launch_joy_teleop")
    launch_rosbag_recorder = LaunchConfiguration("launch_rosbag_recorder")
    launch_small_gicp_relocalization = LaunchConfiguration("launch_small_gicp_relocalization")
    launch_localization_fusion = LaunchConfiguration("launch_localization_fusion")
    lidar_mount_mode = LaunchConfiguration("lidar_mount_mode")
    gimbal_use_base_footprint_odom = LaunchConfiguration("gimbal_use_base_footprint_odom")
    launch_fake_vel_transform = LaunchConfiguration("launch_fake_vel_transform")
    launch_chassis_vel_transform = LaunchConfiguration("launch_chassis_vel_transform")
    fake_vel_output_topic = LaunchConfiguration("fake_vel_output_topic")
    chassis_vel_input_topic = LaunchConfiguration("chassis_vel_input_topic")
    mpc_cmd_vel_topic = LaunchConfiguration("mpc_cmd_vel_topic")
    chassis_vel_output_topic = LaunchConfiguration("chassis_vel_output_topic")
    launch_cmd_vel_arbiter = LaunchConfiguration("launch_cmd_vel_arbiter")
    require_serial_link = LaunchConfiguration("require_serial_link")
    require_gimbal_status = LaunchConfiguration("require_gimbal_status")
    launch_behavior = LaunchConfiguration("launch_behavior")
    launch_lidar_static_tf = LaunchConfiguration("launch_lidar_static_tf")
    lidar_static_tf_x = LaunchConfiguration("lidar_static_tf_x")
    lidar_static_tf_y = LaunchConfiguration("lidar_static_tf_y")
    lidar_static_tf_z = LaunchConfiguration("lidar_static_tf_z")
    lidar_static_tf_roll = LaunchConfiguration("lidar_static_tf_roll")
    lidar_static_tf_pitch = LaunchConfiguration("lidar_static_tf_pitch")
    lidar_static_tf_yaw = LaunchConfiguration("lidar_static_tf_yaw")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    slam = LaunchConfiguration("slam")
    localization_prior = IfElseSubstitution(slam, "False", launch_small_gicp_relocalization)

    lidar_static_tf_enabled = PythonExpression([
        "'", use_sim_time, "'.lower() == 'false' and '", launch_lidar_static_tf,
        "'.lower() == 'true'",
    ])
    declarations = [
        DeclareLaunchArgument("use_identified_odometry", default_value=defaults["use_identified_odometry"]),
        DeclareLaunchArgument("robot_name", default_value=defaults["robot_name"]),
        DeclareLaunchArgument(
            "chassis_type",
            default_value="",
            description="Optional override ('swerve' or 'omni_x'); empty reads chassis_profile.chassis_type from params_file.",
        ),
        DeclareLaunchArgument(
            "chassis_params_file",
            default_value="",
            description="Optional override; empty auto-resolves chassis_<chassis_type>.yaml alongside params_file.",
        ),
        DeclareLaunchArgument("world", default_value=defaults["world"]),
        DeclareLaunchArgument(
            "map",
            default_value=[TextSubstitution(text=os.path.join(bringup_dir, "map", "")), world, TextSubstitution(text=".yaml")],
        ),
        DeclareLaunchArgument(
            "prior_pcd_file",
            default_value=[TextSubstitution(text=os.path.join(bringup_dir, "pcd", "")), world, TextSubstitution(text=".pcd")],
        ),
        DeclareLaunchArgument("namespace", default_value=defaults["namespace"]),
        DeclareLaunchArgument("use_sim_time", default_value=defaults["use_sim_time"]),
        DeclareLaunchArgument(
            "params_file", default_value=os.path.join(bringup_dir, "params", "node_params.yaml"),
            description="Formal serial, behavior, transform, localization, map, planning and control parameters.",
        ),
        DeclareLaunchArgument(
            "rviz_config_file", default_value=os.path.join(bringup_dir, "rviz", "sentry_default_view.rviz"),
        ),
        DeclareLaunchArgument("rviz_force_software", default_value=defaults["rviz_force_software"]),
        DeclareLaunchArgument("use_robot_state_pub", default_value=defaults["use_robot_state_pub"]),
        DeclareLaunchArgument("use_rviz", default_value=defaults["use_rviz"]),
        DeclareLaunchArgument("launch_joy_teleop", default_value=defaults["launch_joy_teleop"]),
        DeclareLaunchArgument("launch_rosbag_recorder", default_value=defaults["launch_rosbag_recorder"]),
        DeclareLaunchArgument(
            "launch_small_gicp_relocalization",
            default_value=defaults["launch_small_gicp_relocalization"],
        ),
        DeclareLaunchArgument(
            "launch_localization_fusion",
            default_value=defaults["launch_localization_fusion"],
        ),
        DeclareLaunchArgument(
            "lidar_mount_mode",
            default_value="chassis",
            description="LiDAR mount mode: 'chassis' (fixed on chassis) or 'gimbal' (mounted on big yaw).",
        ),
        DeclareLaunchArgument(
            "gimbal_use_base_footprint_odom",
            default_value="True",
            description="In gimbal mode, output odometry/localization in base_footprint (chassis frame) and disable linear big_yaw rotation.",
        ),
        # Unified Plan A chassis-frame velocity (no fake_vel_transform by default; zero-rotation compat TF kept).
        # Under lidar_mount_mode:=gimbal, chassis_vel_transform stays active as the velocity guard/limiter
        # (and optional big_yaw linear compensator when gimbal_use_base_footprint_odom:=False).
        DeclareLaunchArgument("launch_fake_vel_transform", default_value="False"),
        DeclareLaunchArgument(
            "launch_chassis_vel_transform",
            default_value=PythonExpression([
                "'True' if '", lidar_mount_mode, "'.lower() == 'gimbal' else 'False'",
            ]),
        ),
        DeclareLaunchArgument(
            "mpc_cmd_vel_topic",
            default_value=IfElseSubstitution(
                launch_fake_vel_transform,
                "/cmd_vel/autonomy_raw",
                IfElseSubstitution(launch_chassis_vel_transform, "/cmd_vel/autonomy_gimbal", "/cmd_vel/autonomy"),
            ),
        ),
        DeclareLaunchArgument(
            "fake_vel_output_topic",
            default_value=IfElseSubstitution(launch_chassis_vel_transform, "/cmd_vel/autonomy_gimbal", "/cmd_vel/autonomy"),
        ),
        DeclareLaunchArgument(
            "chassis_vel_input_topic",
            default_value=IfElseSubstitution(launch_fake_vel_transform, "/cmd_vel/autonomy_gimbal", mpc_cmd_vel_topic),
        ),
        DeclareLaunchArgument("chassis_vel_output_topic", default_value=defaults["chassis_vel_output_topic"]),
        DeclareLaunchArgument("launch_cmd_vel_arbiter", default_value=defaults["launch_cmd_vel_arbiter"]),
        DeclareLaunchArgument(
            "require_serial_link",
            default_value=IfElseSubstitution(use_robot_state_pub, "False", "True"),
        ),
        DeclareLaunchArgument("require_gimbal_status", default_value=defaults["require_gimbal_status"]),
        DeclareLaunchArgument("launch_behavior", default_value=defaults["launch_behavior"]),
        DeclareLaunchArgument("launch_lidar_static_tf", default_value=defaults["launch_lidar_static_tf"]),
        # Mid360 static extrinsic relative to gimbal_yaw_odom; empty auto-resolves from
        # params/launch_defaults.yaml according to (lidar_mount_mode, resolved chassis_type).
        DeclareLaunchArgument("lidar_static_tf_x", default_value=""),
        DeclareLaunchArgument("lidar_static_tf_y", default_value=""),
        DeclareLaunchArgument("lidar_static_tf_z", default_value=""),
        DeclareLaunchArgument("lidar_static_tf_roll", default_value=""),
        DeclareLaunchArgument("lidar_static_tf_pitch", default_value=""),
        DeclareLaunchArgument("lidar_static_tf_yaw", default_value=""),
        DeclareLaunchArgument("use_respawn", default_value=defaults["use_respawn"]),
        DeclareLaunchArgument("log_level", default_value=defaults["log_level"]),
        DeclareLaunchArgument("slam", default_value=defaults["slam"]),
    ]

    def _apply_resolved_chassis(context):
        chassis, cp_file = _resolve_chassis_from_params(
            params_file.perform(context),
            bringup_dir,
            chassis_type.perform(context),
            chassis_params_file.perform(context),
        )
        mode = lidar_mount_mode.perform(context).strip().lower()
        ext_cfg = (
            ext_omni_gimbal
            if (mode == "gimbal" and chassis == "omni_x")
            else (ext_gimbal if mode == "gimbal" else ext_chassis)
        )
        actions = [
            SetLaunchConfiguration("chassis_type", chassis),
            SetLaunchConfiguration("chassis_params_file", cp_file),
        ]
        lc = context.launch_configurations
        for axis in ("x", "y", "z", "roll", "pitch", "yaw"):
            arg_name = f"lidar_static_tf_{axis}"
            if not lc.get(arg_name, "").strip():
                actions.append(SetLaunchConfiguration(arg_name, str(ext_cfg[axis])))
        return actions

    resolve_chassis = OpaqueFunction(function=_apply_resolved_chassis)
    prior_preflight = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_bringup_dir, "launch", "prior_pcd_preflight.launch.py")),
        condition=UnlessCondition(slam),
        launch_arguments={
            "world": world, "prior_pcd_file": prior_pcd_file,
            "launch_small_gicp_relocalization": localization_prior,
        }.items(),
    )
    serial_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(serial_bringup_dir, "launch", "standard_robot_pp_ros2.launch.py")),
        condition=UnlessCondition(use_robot_state_pub),
        launch_arguments={
            "robot_name": robot_name, "namespace": namespace, "params_file": params_file,
            "launch_robot_decision": "False", "use_rviz": "False", "use_respawn": use_respawn,
            "log_level": log_level,
        }.items(),
    )
    lidar_static_tf = Node(
        package="tf2_ros", executable="static_transform_publisher",
        name="static_tf_gimbal_yaw_odom_to_front_mid360", namespace=namespace,
        condition=IfCondition(lidar_static_tf_enabled), output="screen",
        arguments=[
            "--x", lidar_static_tf_x, "--y", lidar_static_tf_y, "--z", lidar_static_tf_z,
            "--roll", lidar_static_tf_roll, "--pitch", lidar_static_tf_pitch, "--yaw", lidar_static_tf_yaw,
            "--frame-id", "gimbal_yaw_odom", "--child-frame-id", "front_mid360",
        ], parameters=[{"use_sim_time": use_sim_time}],
    )
    gimbal_status_bridge = Node(
        package="standard_robot_pp_ros2", executable="gimbal_yaw_status_bridge_node",
        name="gimbal_yaw_status_bridge", namespace=namespace,
        condition=IfCondition(require_gimbal_status), output="screen", respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, {"use_sim_time": use_sim_time}], arguments=["--ros-args", "--log-level", log_level],
    )
    active_nav_frame = PythonExpression([
        "'base_footprint' if ('", lidar_mount_mode, "'.lower() == 'gimbal' and '",
        gimbal_use_base_footprint_odom, "'.lower() == 'true') else 'gimbal_yaw_odom'",
    ])
    rog_map_base_ground_offset = ParameterValue(
        PythonExpression([
            f"{ext_gimbal['base_footprint_ground_offset']} if ('", lidar_mount_mode,
            "'.lower() == 'gimbal' and '", gimbal_use_base_footprint_odom,
            f"'.lower() == 'true') else ({ext_omni_gimbal['base_ground_offset']} if ('",
            lidar_mount_mode, "'.lower() == 'gimbal' and '", chassis_type,
            f"'.lower() == 'omni_x') else ({ext_gimbal['base_ground_offset']} if '",
            lidar_mount_mode, f"'.lower() == 'gimbal' else {ext_chassis['base_ground_offset']}))",
        ]),
        value_type=float,
    )
    # One process runs /ats_rog_map and the planning-map owner /ats_rog_map_adapter
    # (in-process projection). Without `name=` the override dict lands under '/**'
    # so both nodes receive it; the shared key require_odom_identity means the same
    # in both, and YAML sections stay keyed by node name.
    rog_map = Node(
        package="ats_rog_map", executable="ats_rog_map_node", namespace=namespace,
        output="screen", respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, chassis_params_file, {
            "use_sim_time": use_sim_time,
            "base_frame": active_nav_frame,
            "robot_frame": active_nav_frame,
            "odom_layer.base_ground_offset": rog_map_base_ground_offset,
            "require_odom_identity": ParameterValue(use_identified_odometry, value_type=bool),
            "require_localization_status": launch_localization_fusion,
            "mapping_mode": ParameterValue(slam, value_type=bool),
            "allow_missing_static_map": ParameterValue(slam, value_type=bool),
            "robot_unknown_clear_footprint": ParameterValue(slam, value_type=bool),
            "use_static_map_obstacles": ParameterValue(
                PythonExpression(["'", slam, "'.lower() != 'true'"]), value_type=bool),
        }],
        arguments=["--ros-args", "--log-level", log_level],
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_bringup_dir, "launch", "rm_navigation_reality_launch.py")),
        launch_arguments={
            "assets_dir": bringup_dir,
            "chassis_type": chassis_type, "chassis_params_file": chassis_params_file,
            "world": world, "map": map_yaml_file, "prior_pcd_file": prior_pcd_file,
            "namespace": namespace, "use_sim_time": use_sim_time, "params_file": params_file,
            "use_robot_state_pub": use_robot_state_pub, "use_rviz": "False",
            "launch_joy_teleop": launch_joy_teleop,
            "launch_small_gicp_relocalization": localization_prior,
            "slam": slam,
            "use_identified_odometry": use_identified_odometry,
            "launch_localization_fusion": launch_localization_fusion,
            "lidar_mount_mode": lidar_mount_mode,
            "gimbal_use_base_footprint_odom": gimbal_use_base_footprint_odom,
            "launch_fake_vel_transform": launch_fake_vel_transform,
            "launch_chassis_vel_transform": launch_chassis_vel_transform,
            "fake_vel_output_topic": fake_vel_output_topic,
            "chassis_vel_input_topic": chassis_vel_input_topic,
            "chassis_vel_output_topic": chassis_vel_output_topic,
            "mpc_cmd_vel_topic": mpc_cmd_vel_topic,
            "launch_cmd_vel_arbiter": launch_cmd_vel_arbiter,
            "require_serial_link": require_serial_link,
            "require_gimbal_status": require_gimbal_status, "use_respawn": use_respawn,
            "log_level": log_level,
        }.items(),
    )
    behavior = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ats_sentry_behavior"), "launch", "ats_sentry_behavior_launch.py")
        ),
        condition=IfCondition(launch_behavior),
        launch_arguments={
            "namespace": namespace, "use_sim_time": use_sim_time, "params_file": params_file,
            "log_level": log_level,
        }.items(),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace, "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file, "rviz_force_software": rviz_force_software,
        }.items(),
    )
    rosbag = Node(
        package="rosbag2_composable_recorder", executable="composable_recorder_node", name="rosbag_recorder",
        namespace=namespace, condition=IfCondition(launch_rosbag_recorder), output="screen",
        respawn=use_respawn, respawn_delay=2.0, parameters=[params_file, {"use_sim_time": use_sim_time}],
        arguments=["--ros-args", "--log-level", log_level],
    )

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"))
    ld.add_action(SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1"))
    for declaration in declarations:
        ld.add_action(declaration)
    ld.add_action(resolve_chassis)
    ld.add_action(prior_preflight)
    for action in (serial_driver, lidar_static_tf, gimbal_status_bridge, rog_map,
                   navigation, behavior, rviz, rosbag):
        ld.add_action(action)
    return ld
