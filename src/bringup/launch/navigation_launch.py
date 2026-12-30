"""Run stereo VIO, LAS2 and SCAN with live or recorded input."""

import json
import math
import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(path, arguments):
    """Include a launch file with arguments scoped to its own group."""
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items(),
    )])

def _require_package(name, *resources):
    """Return an installed navigation package's share path, checking required files."""
    try:
        share = Path(get_package_share_directory(name))
    except PackageNotFoundError as error:
        raise RuntimeError(
            f"Missing navigation package '{name}'. Rebuild with dependencies and load the SDK. "
            "For stereo without planning, launch bringup vio_las2_mapping_launch.py."
        ) from error
    for resource in resources:
        if not (share / resource).is_file():
            raise RuntimeError(f"Missing navigation resource: {share / resource}")
    return share

def localization_models(value, *, allow_native=False):
    """Resolve the same pair of retrieval and matching models for export and navigation."""
    root = Path(value("model_path")).expanduser().resolve().parent
    files = {
        "cosplace_config_file": root / "cosplace/cosplace.yaml",
        "cosplace_model_file": root / "cosplace/cosplace_resnet50_512.q.onnx",
        "aliked_manifest_file": root / "aliked/aliked_manifest.json",
    }
    # An existing live SLAM deployment can still use the SDK's native descriptors.
    if allow_native and not any(value(name) for name in files) and not all(
            path.is_file() for path in files.values()):
        return {}
    for name, default in files.items():
        path = Path(value(name) or default).expanduser()
        if not path.is_file():
            raise ValueError(f"{name} must be an existing file: {path}")
        files[name] = str(path.resolve())
    return files

def _setup(context):
    """Validate all selected profile resources before launching either planner."""
    site_paths = {}

    def value(name):
        """Resolve paths from a single site or the individual legacy arguments."""
        if name in site_paths:
            return str(site_paths[name])
        return LaunchConfiguration(name).perform(context)

    def require_path(name, *, directory=False):
        """Return the requested file or directory path after checking its type."""
        raw = value(name)
        path = Path(raw).expanduser()
        exists = path.is_dir() if directory else path.is_file()
        if not raw or not exists:
            kind = "directory" if directory else "file"
            raise ValueError(f"{name} must be an existing {kind}: {raw}")
        return str(path.resolve())

    replay = value("source") == "replay"
    if replay and value("input_file"):
        raise ValueError("Select either a recording session or a stereo MP4")
    if value("site_directory"):
        site = Path(require_path("site_directory", directory=True))
        site_paths.update({
            "visual_map_directory": site / "visual",
            "tomogram_file": site / "planning" / "nav_map.npz",
            "map_from_visual_map_file": site / "map_from_visual_map.json",
        })
        if not value("pct_config_file") and (site / "planning" / "pct.yaml").is_file():
            site_paths["pct_config_file"] = site / "planning" / "pct.yaml"
        if not replay:
            imu = site / "imu_calibration.yaml"
            site_paths.update({
                "camera_config_file": site / "camera.json",
                "calibration_file": site / "calibration.yaml",
                "imu_calibration_file": imu if imu.is_file() else site / "calibration.yaml",
            })
    saved_map = bool(site_paths) or value("profile") == "saved_map"
    go2_affinity = not replay and value("go2_cpu_affinity") == "true"
    navigation_prefix = "taskset -c 5" if go2_affinity else None
    screen = value("enable_screen")
    body_height = float(value("body_height"))
    if not math.isfinite(body_height) or body_height < 0:
        raise ValueError("body_height must be finite and nonnegative")

    bringup = Path(__file__).parent
    bridge = _require_package("navigation_bridge", "launch/navigation_bridge_launch.py")
    scan_resources = ["launch/real_launch.py"]
    if saved_map:
        _require_package("pct_global_planner")
        scan_resources.append("config/pct.yaml")
    scan = _require_package("scan_planner", *scan_resources)
    prefix = "/replay" if replay else ""
    map_frame = "map"
    map_pose_topic = "/localization/map_pose"
    sensing = {
        "model_path": require_path("model_path"),
    }
    if replay:
        if value("left_eye_side") != "config":
            raise ValueError("Replay uses the recorded camera.json. Leave left_eye_side=config")
        session = require_path("session_directory", directory=True)
        output = value("output_directory")
        if not output:
            raise ValueError("output_directory is required for replay")
        output = Path(output).expanduser().resolve()
        calibration = str(output / "calibration.yaml")
        sensing.update({
            "session_directory": session,
            "output_directory": str(output),
            "replay_start_paused": value("replay_start_paused"),
            "replay_realtime": value("replay_realtime"),
            "enable_screen": screen,
            "enable_replay_depth": "true",
            "odometry_mode": "vio",
        })
        sensing_launch = "vio_replay_launch.py"
    else:
        calibration = require_path("calibration_file")
        sensing.update({
            "camera_config_file": require_path("camera_config_file"),
            "left_eye_side": value("left_eye_side"),
            "calibration_file": calibration,
            "imu_calibration_file": require_path("imu_calibration_file"),
            "use_imu": "true",
            "rotation_bridge_enabled": value("rotation_bridge_enabled"),
            "separate_stereo_ingress": value("separate_stereo_ingress"),
            "enable_mapping": screen,
            "enable_gles_drm": screen,
            "desktop_viewer_enabled": "false",
            "enable_rtsp": "false",
            "enable_esdf_rtsp": "false",
            "publish_las2_preview": value("publish_las2_preview"),
            "las2_preview_visualization": value("las2_preview_visualization"),
            "las2_preview_disparity_max": value("las2_preview_disparity_max"),
        })
        if site_paths:
            # The saved camera snapshot is the geometry used by both mapping passes.
            camera = json.loads(Path(sensing["camera_config_file"]).read_text(encoding="utf-8"))
            streams = camera["streams"]
            output = streams["left"]["output"]
            sensing.update({
                "left_topic": streams["left"]["topic"],
                "right_topic": streams["right"]["topic"],
                "camera_full_topic": streams["full"]["topic"],
                "imu_topic": camera["imu"]["raw"]["ros_topic"],
                "image_width": str(output["width"]),
                "image_height": str(output["height"]),
            })
        if value("input_file"):
            sensing.update({
                "input_file": require_path("input_file"),
                "file_packet_reader": "libavformat",
            })
        sensing_launch = "vio_las2_mapping_launch.py"

    bridge_args = {
        "bridge_config": require_path("bridge_config") if value("bridge_config") else "",
        "image_pose_topic": prefix + "/vio/pose/image",
        "gravity_topic": prefix + "/vio/gravity",
        "depth_topic": prefix + "/las2/depth_desc",
        "world_frame": "odom",
        "shm_name": value("shm_name"),
        "sensor_tf_from_base": "true",
    }
    local_goal = value("local_goal_topic") or (
        "/navigation/local_goal" if saved_map else "/move_base_simple/goal"
    )
    scan_args = {
        "frame_id": "odom",
        "sensor_type": "lidar",
        "need_extrinsic": "false",
        "use_navigation_shm": "true",
        "navigation_shm_name": value("shm_name"),
        "body_height": str(body_height),
        "body_pose_topic": prefix + "/nav/body_odom",
        "sensor_pose_topic": prefix + "/nav/sensor_odom",
        "cloud_topic": prefix + "/nav/depth_cloud",
        "goal_topic": local_goal,
        "cmd_vel_topic": value("cmd_vel_topic"),
        "controller_native_dds": "false",
        "dds_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"),
        "global_planner": "none",
    }
    if go2_affinity:
        sensing.update({
            "_go2_cpu_affinity": "true",
            "las2_instance_count": "1",
            "las2_threads_per_instance": "2",
            "las2_core_affinity": "8;9",
        })
        # Each include is scoped so SCAN and the bridge cannot pin other nodes.
        for arguments in (bridge_args, scan_args):
            arguments.update({"launch-prefix": navigation_prefix, "launch-prefix-filter": ""})
    actions = []
    if saved_map:
        map_goal = value("map_goal_topic")
        # Search costs and layer connectivity belong to the site. Keep the topic and
        # frame overrides below so a site file cannot redirect navigation commands.
        pct_config = (require_path("pct_config_file") if value("pct_config_file")
                      else str(scan / "config" / "pct.yaml"))
        if not map_goal or map_goal == local_goal:
            raise ValueError("Saved-map and local goals require distinct topics")
        same_frame = value("visual_map_is_planning_map") == "true"
        transform_file = value("map_from_visual_map_file")
        if bool(transform_file) == same_frame:
            raise ValueError("Choose visual_map_is_planning_map or map_from_visual_map_file")
        # Relocalization runs as its own process and never touches local
        # tracking: it reports verified left-camera poses of the visual map,
        # and the bridge turns them into map -> odom and the navigation state.
        visual_map_frame = "visual_map"
        relocalization = {
            "left_topic": sensing.get("left_topic", prefix + "/camera/left/frame_desc"),
            "right_topic": sensing.get("right_topic", prefix + "/camera/right/frame_desc"),
            "calibration_file": calibration,
            "image_width": int(sensing.get("image_width", value("image_width"))),
            "image_height": int(sensing.get("image_height", value("image_height"))),
            "map_directory": require_path("visual_map_directory", directory=True),
            "map_frame": visual_map_frame,
            "pose_topic": map_pose_topic,
            "navigation_state_topic": "/navigation/localization_state",
            "cosplace_top_k": int(value("cosplace_top_k")),
            "query_interval_sec": float(value("query_interval_sec")),
            "reference_query_interval_sec": float(value("reference_query_interval_sec")),
            "reference_recovery_after_sec": float(value("reference_recovery_after_sec")),
            "reference_recovery_interval_sec": float(value("reference_recovery_interval_sec")),
        }
        relocalization.update(localization_models(value))
        if site_paths and not (Path(relocalization["map_directory"]) / "map.bin").is_file():
            raise ValueError("Missing CosPlace + ALIKED map in the selected site")
        bridge_args.update({
            "enable_map_alignment": "true",
            "map_frame": map_frame,
            "native_map_frame": visual_map_frame,
            "global_map_pose_topic": map_pose_topic,
            "tracking_mode_topic": prefix + "/vio/tracking_mode",
            "map_from_visual_map_file": (
                require_path("map_from_visual_map_file") if transform_file else ""),
        })
        path_topic = "/navigation/initial_path"
        scan_args.update({
            "global_planner": "external",
            "allow_local_fallback": "false",
            "reference_frame": map_frame,
            "reference_alignment_topic": "/navigation/map_to_odom",
            # The controller moves only while the bridge reports LOCALIZED.
            "controller_localization_status_topic": "/navigation/localization_state",
            "initial_path_topic": path_topic,
            "global_path_is_body_height": "true",
            "reject_negative_goal_z": "false",
        })
        # CosPlace and ALIKED each use one EP worker, both pinned to CPU 10.
        relocalization_env = {
            "SPACEMIT_EP_INTRA_THREAD_NUM": "1",
            "SPACEMIT_EP_INTRA_THREAD_AFFINITY": "10",
        } if go2_affinity else {}
        actions.extend([
            Node(package="vio", executable="relocalization_node", name="relocalization",
                 prefix="taskset -c 4" if go2_affinity else None,
                 additional_env=relocalization_env,
                 on_exit=[Shutdown(reason="Saved-map relocalization stopped")],
                 output="screen", parameters=[relocalization]),
            Node(package="pct_global_planner", executable="navigation_global_route",
                 prefix=navigation_prefix,
                 name="navigation_global_route", output="screen", parameters=[
                     pct_config,
                     {
                         "tomogram_file": require_path("tomogram_file"),
                         "map_frame": map_frame,
                         "body_pose_topic": "/planning/body_odom",
                         "body_height": body_height,
                         "input_goal_topic": map_goal,
                         "output_path_topic": path_topic,
                     },
                 ]),
        ])
    return [
        _include(bridge / "launch/navigation_bridge_launch.py", bridge_args),
        _include(bringup / sensing_launch, sensing),
        *actions,
        _include(scan / "launch" / "real_launch.py", scan_args),
    ]


def generate_launch_description():
    """Declare live and replay navigation options and build the selected graph."""
    camera_share = FindPackageShare("camera_io")
    return LaunchDescription(
        [
            DeclareLaunchArgument("source", default_value="live", choices=["live", "replay"]),
            DeclareLaunchArgument("profile", default_value="local", choices=["local", "saved_map"]),
            DeclareLaunchArgument(
                "go2_cpu_affinity",
                default_value="false",
                choices=["true", "false"],
                description="Pin live Go2 sensing, inference and navigation on K3",
            ),
            DeclareLaunchArgument(
                "rotation_bridge_enabled",
                default_value="true",
                choices=["true", "false"],
                description="Live VIO rotation bridge",
            ),
            DeclareLaunchArgument(
                "separate_stereo_ingress",
                default_value="true",
                choices=["true", "false"],
                description="Live VIO stereo callback group",
            ),
            DeclareLaunchArgument(
                "left_eye_side",
                default_value="config",
                choices=["config", "left", "right"],
                description="Live cam0 side in the packed frame or JSON order",
            ),
            DeclareLaunchArgument(
                "site_directory", default_value="",
                description="Load a complete saved site including calibration and planning map",
            ),
            DeclareLaunchArgument(
                "input_file", default_value="",
                description="Use an original stereo MJPEG MP4 in place of the live camera",
            ),
            DeclareLaunchArgument(
                "model_path", default_value=os.environ.get(
                    "LAS2_MODEL_PATH", str(
                        Path.home() / ".cache/models/vision/LAS2_M_288x384.fp16.onnx")),
                description="LAS2 stereo depth model",
            ),
            DeclareLaunchArgument(
                "camera_config_file",
                default_value=PathJoinSubstitution(
                    [
                        camera_share,
                        "config",
                        "usb_stereo_4000x1200.json",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value=PathJoinSubstitution(
                    [
                        camera_share,
                        "config",
                        "0.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "imu_calibration_file", default_value=LaunchConfiguration("calibration_file")
            ),
            DeclareLaunchArgument("bridge_config", default_value=""),
            DeclareLaunchArgument("shm_name", default_value="/uav_navigation_input_v1"),
            DeclareLaunchArgument("body_height", default_value="0.4"),
            DeclareLaunchArgument(
                "local_goal_topic",
                default_value="",
                description="Local goals for profile=local, default /move_base_simple/goal",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="/navigation/cmd_vel",
                description="SCAN controller velocity output",
            ),
            DeclareLaunchArgument(
                "session_directory", default_value="", description="Recording to replay"
            ),
            DeclareLaunchArgument(
                "output_directory", default_value="", description="New directory for replay results"
            ),
            DeclareLaunchArgument(
                "replay_start_paused", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "replay_realtime", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "enable_screen",
                default_value="false",
                choices=["true", "false"],
                description="Show stereo depth and mapping on the board's screen",
            ),
            DeclareLaunchArgument(
                "publish_las2_preview",
                default_value=LaunchConfiguration("enable_screen"),
                choices=["true", "false"],
                description="Publish live LAS2 preview frames",
            ),
            DeclareLaunchArgument(
                "las2_preview_visualization", default_value="depth", choices=["depth", "disparity"]
            ),
            DeclareLaunchArgument("las2_preview_disparity_max", default_value="128.0"),
            DeclareLaunchArgument("image_width", default_value="640"),
            DeclareLaunchArgument("image_height", default_value="400"),
            DeclareLaunchArgument(
                "visual_map_directory",
                default_value="",
                description="Saved VSLAM map used for relocalization",
            ),
            DeclareLaunchArgument(
                "cosplace_config_file",
                default_value="",
                description="CosPlace and ALIKED default to the LAS2 model directory.",
            ),
            DeclareLaunchArgument("cosplace_model_file", default_value=""),
            DeclareLaunchArgument("cosplace_top_k", default_value="5"),
            DeclareLaunchArgument("aliked_manifest_file", default_value=""),
            DeclareLaunchArgument("query_interval_sec", default_value="0.2"),
            DeclareLaunchArgument("reference_query_interval_sec", default_value="1.0"),
            DeclareLaunchArgument("reference_recovery_after_sec", default_value="10.0"),
            DeclareLaunchArgument("reference_recovery_interval_sec", default_value="0.2"),
            DeclareLaunchArgument(
                "visual_map_is_planning_map", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "map_from_visual_map_file",
                default_value="",
                description="Rigid transform from visual map to planning map",
            ),
            DeclareLaunchArgument("tomogram_file", default_value=""),
            DeclareLaunchArgument(
                "pct_config_file",
                default_value="",
                description="Site PCT ROS parameter file for the selected tomogram",
            ),
            DeclareLaunchArgument("map_goal_topic", default_value="/move_base_simple/goal"),
            OpaqueFunction(function=_setup),
        ]
    )
