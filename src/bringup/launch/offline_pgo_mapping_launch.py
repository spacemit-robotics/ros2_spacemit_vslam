"""Reconstruct a saved navigation site from one K3 stereo MJPEG recording."""

import json
import math
import os
from pathlib import Path
import runpy
import signal

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import ExecutableInPackage


def _check_depth_models(manifest_file, depth_model):
    """Reject legacy manifests that feed the DMA model to the tensor matcher."""
    manifest = Path(manifest_file)
    config = json.loads(manifest.read_text(encoding="utf-8"))
    tensor_path = config.get("las2") if isinstance(config, dict) else None
    if not isinstance(tensor_path, str) or not tensor_path:
        raise ValueError(f"Missing las2 entry in {manifest}")
    tensor_model = manifest.parent / tensor_path
    if not tensor_model.is_file():
        raise ValueError(f"Missing tensor LAS2 model: {tensor_model}")
    if depth_model.samefile(tensor_model):
        raise ValueError(
            "The ALIKED tensor matcher and ROS depth node need different LAS2 models. "
            "Back up the manifest and rerun configure_navigation_models.py with --replace."
        )

def _on_exit(node, callback):
    """Advance only on clean completion. Never start the next pass during shutdown."""
    def handle(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f"{event.process_name} exited with status {event.returncode}")
        return callback()

    return RegisterEventHandler(OnProcessExit(target_action=node, on_exit=handle))

def _replay(producer, consumers, next_phase, outputs_ready=None):
    """Drain the replay and advance once its output files are complete."""
    active = set(consumers)
    completed = False
    advanced = False

    def stop_consumers():
        nonlocal completed
        completed = True
        return [EmitEvent(event=SignalProcess(
            signal_number=signal.SIGINT, process_matcher=matches_action(node)
        )) for node in consumers]

    def advance(context=None):
        nonlocal advanced
        if advanced or (context is not None and context.is_shutdown):
            return []
        if active:
            if outputs_ready is None:
                return []
            # PowerVR can spend minutes flushing after LAS2 closes its final summary.
            # The CPU planner needs the exported surface, not a released GPU context.
            if not outputs_ready():
                return [TimerAction(period=0.5, actions=[OpaqueFunction(function=advance)])]
        advanced = True
        return next_phase()

    def drained(node):
        if not completed:
            raise RuntimeError("Mapping consumer stopped before the end of the recording")
        active.remove(node)
        return advance()

    return [
        _on_exit(producer, stop_consumers),
        *[_on_exit(node, lambda node=node: drained(node)) for node in consumers],
        *consumers, producer,
    ]

def _setup(context, contract):
    """Reuse the live camera, VIO, LAS2 and mapping configurations for both passes."""
    def value(name):
        return LaunchConfiguration(name).perform(context)

    script = Path(__file__).parents[1] / "scripts/offline_pgo_map.py"
    site_type = runpy.run_path(str(script))["MappingSite"]
    stop_after_trajectory = value("stop_after_trajectory") == "true"
    if stop_after_trajectory and value("trajectory_site"):
        raise ValueError("Use stop_after_trajectory only when computing a new trajectory")
    model = Path(value("model_path")).expanduser().resolve()
    window = int(value("max_inflight"))
    if not 1 <= int(value("las2_instance_count")) <= window <= 16:
        raise ValueError("max_inflight must cover the LAS2 workers and be at most 16")
    timeout = float(value("timeout_sec"))
    if not math.isfinite(timeout) or not 0 < timeout <= 86400:
        raise ValueError("timeout_sec must be in (0, 86400]")
    site = site_type(
        value("input_file"), value("site_directory"), value("camera_config_file"),
        value("calibration_file"), value("imu_calibration_file"),
        int(value("camera_fps")), value("trajectory_site")
    )
    layout = runpy.run_path(str(script.with_name("stereo_layout.py")))
    if not site.previous:
        layout["apply_left_eye_side"](site.camera, value("left_eye_side"))
    site.configure_replay(window)
    topics = site.camera["streams"]
    # Keep recorded sensor frames and pose estimates off the live navigation topics.
    inputs = [topics[name]["topic"] for name in ("left", "right", "full")]
    inputs.append(site.camera["imu"]["raw"]["ros_topic"])
    sensor_topics = [(topic, "/offline/" + topic.lstrip("/")) for topic in inputs]

    def consumer(executable, **parameters):
        """Return an offline ROS node with the replay topics and per-stage overrides."""
        nodes = contract["reconstruction_node_options"](offline_mapping=True)
        options = next(item for item in nodes if item["executable"] == executable)
        options.pop("condition")
        if executable == "vio_node":
            # Keep the SDK's automatic model discovery in this run's fresh output
            # directory. Even a board configured for live relocalization needs no
            # neural inference while collecting the native geometric trajectory.
            options["additional_env"].update({
                "SPACEMIT_VSLAM_MODEL_DIR": str(site.visual / "pose_graph"),
                "SPACEMIT_COSPLACE_CONFIG": "",
                "SPACEMIT_COSPLACE_MODEL": "",
                "SPACEMIT_LEARNED_MANIFEST": "",
            })
        options["remappings"] = sensor_topics
        options["parameters"][0].update(parameters)
        options["sigterm_timeout"] = str(max(330.0, timeout)) if executable == "vio_node" else "330"
        options["sigkill_timeout"] = "10"
        return Node(**options)

    def replay(directory, **parameters):
        """Build a replay publisher for the manifest in this stage's directory."""
        return Node(
            package="camera_io", executable="session_replay_publisher", output="screen",
            remappings=sensor_topics, additional_env={"LD_PRELOAD": value("camera_ld_preload")},
            parameters=[{
                "config_file": str(site.camera_file),
                "output_directory": str(directory),
                "offline_source_manifest": str(directory / "manifest.json"),
                "autostart_shutdown_on_failure": True,
                "replay_timeout_sec": timeout,
                **parameters,
            }],
        )

    def slam():
        """Launch stereo and IMU replay to obtain the optimized keyframe trajectory."""
        site.prepare_slam()
        image = topics["left"]["output"]
        vio = consumer(
            "vio_node", camera_config_file=str(site.camera_file), camera_fps=site.fps,
            calibration_file=str(site.calibration), imu_calibration_file=str(site.imu),
            left_topic=topics["left"]["topic"], right_topic=topics["right"]["topic"],
            imu_topic=site.camera["imu"]["raw"]["ros_topic"],
            image_pose_topic="/offline/vio/pose/image", gravity_topic="/offline/vio/gravity",
            tracking_mode_topic="/offline/vio/tracking_mode",
            trajectory_topic="/offline/vio/trajectory", slam_pose_topic="/offline/slam/pose",
            slam_trajectory_topic="/offline/slam/trajectory",
            slam_status_topic="/offline/slam/status", slam_ready_topic="/offline/slam/ready",
            image_width=image["width"], image_height=image["height"], use_imu=True,
            slam_enabled=True, slam_sync_mode=True, slam_trajectory_only=True,
            slam_map_frame="visual_map", slam_map_save_directory=str(site.visual),
            replay_timeout_sec=timeout,
            replay_manifest=str(site.source / "targets.csv"), replay_pause_topic="/replay/paused",
            frame_record_file=str(site.source / "vio_frames.csv"),
            slam_frame_record_file=str(site.source / "slam_live.csv"),
            dma_audit_file=str(site.source / "vio_dma_audit.json"),
        )
        count = site.stats["video_frames"]
        return [LogInfo(msg=f"SLAM: {len(site.targets)}/{count} exposures at {site.fps} FPS"),
                *_replay(replay(site.source), [vio], localization)]

    def localization():
        """Save the trajectory checkpoint before optionally building the localization map."""
        if site.previous:
            site.reuse_trajectory()
        else:
            site.prepare_fusion()
        # Publish the checkpoint before validating any downstream resources. A failed
        # model load or depth pass can be resumed without running the estimator again.
        site.save_trajectory()
        if stop_after_trajectory:
            return [LogInfo(msg=f"Trajectory ready: {site.root} {site.stats}")]
        if not model.is_file():
            raise ValueError(f"Missing LAS2 model: {model}")
        navigation = runpy.run_path(str(Path(__file__).with_name("navigation_launch.py")))
        models = navigation["localization_models"](value)
        _check_depth_models(models["aliked_manifest_file"], model)
        builder = ExecutableInPackage(package="vio", executable="build_localization_map")
        builder_path = builder.perform(context)
        site.select_localization_poses()
        build = ExecuteProcess(
            cmd=[
                builder_path, str(site.video), str(site.root), models["cosplace_config_file"],
                models["cosplace_model_file"], models["aliked_manifest_file"]
            ],
            additional_env={"SPACEMIT_EP_INTRA_THREAD_NUM": "1",
                            "SPACEMIT_EP_INTRA_THREAD_AFFINITY": "10"},
            output="screen",
        )
        return [_on_exit(build, fusion), build]

    def fusion():
        """Replay depth against frozen poses once the localization map is complete."""
        if not (site.visual / "map.bin").is_file():
            raise ValueError("CosPlace + ALIKED map export did not complete")
        # Only LAS2 needs fixed USB crops. On resume, use the recorded eye order.
        crops = layout["las2_crop_parameters"](layout["resolve_layout"](site.camera))
        pose_topic = "/offline/final_pose"
        depth_topic = "/offline/las2/depth_desc"
        ack = "/offline_map/fusion_ack"
        ready = "/offline_map/ready"
        complete = "/offline_las2/complete"
        warmup = "/offline/las2/ready"
        las2 = consumer(
            "las2_node", model_path=str(model), calibration_file=str(site.calibration),
            input_topic=topics["full"]["topic"], output_topic=depth_topic, pose_gate_topic="",
            ready_topic=warmup, publish_preview=False, offline_lossless=True,
            offline_window_size=window, offline_expected_frames=len(site.fusion),
            offline_ack_topic=ack, offline_complete_topic=complete,
            offline_summary_file=str(site.planning / "las2_summary.json"),
            **crops,
        )
        mapping = consumer(
            "mapping_node", pose_topic=pose_topic, depth_topic=depth_topic, world_frame="map",
            offline_ack_topic=ack, offline_ready_topic=ready, queue_depth=window,
            mapping_enabled=True, gravity_align_map=False, map_clearing_radius_m=0.0,
            enable_gles_drm=False, feature_panel_enabled=False, performance_overlay=False,
            surface_pcd_file=str(site.planning / "map.pcd"),
        )
        source = replay(
            site.planning, replay_publish_imu=False, replay_publish_full=True,
            replay_pose_file=str(site.root / "trajectory.csv"), replay_pose_topic=pose_topic,
            replay_ack_topic=ack, replay_ready_topic=ready, replay_display_ready_topic=warmup,
            replay_completion_topic=complete, replay_max_inflight=window,
        )
        return [LogInfo(msg=f"Depth fusion: {len(site.fusion)} aligned poses"),
                *_replay(source, [mapping, las2], planning, site.fusion_outputs_ready)]

    def planning():
        """Validate the surface export before generating the planner's tomogram."""
        site.check_fusion()
        # This is a standalone PCT program. Node would append ROS-only arguments.
        executable = ExecutableInPackage(
            package="pct_global_planner", executable="pct_generate_tomogram")
        planner = ExecuteProcess(
            cmd=[
                executable, "--input", str(site.planning / "map.pcd"),
                "--output", str(site.planning / "nav_map.npz"),
                "--frame-id", "map",
                "--ground-height", str(site.slicing_base(value("ground_height")))
            ],
            output="screen",
        )
        return [_on_exit(planner, finish), planner]

    def finish():
        site.finish()
        return [LogInfo(msg=f"Navigation site ready: {site.root} {site.stats}")]

    if site.previous:
        return localization()
    index = replay(site.index, input_file=str(site.video), offline_source_manifest="")
    return [_on_exit(index, slam), index]

def generate_launch_description():
    """Expose the original MP4, one destination and the existing reconstruction settings."""
    contract = runpy.run_path(str(Path(__file__).with_name("vio_las2_mapping_launch.py")))
    model = os.environ.get("LAS2_MODEL_PATH", str(
        Path.home() / ".cache/models/vision/LAS2_M_288x384.fp16.onnx"))
    return LaunchDescription([
        DeclareLaunchArgument("site_directory"),
        DeclareLaunchArgument(
            "stop_after_trajectory", default_value="false", choices=["true", "false"],
            description="Stop after VSLAM and save the poses for a later trajectory_site run"),
        DeclareLaunchArgument(
            "trajectory_site", default_value="",
            description="Reuse the optimized trajectory for the same video"),
        DeclareLaunchArgument(
            "timeout_sec", default_value="600.0",
            description="Maximum wait per frame, including a synchronous loop closure on K3"),
        DeclareLaunchArgument("max_inflight", default_value="16"),
        DeclareLaunchArgument("las2_instance_count", default_value="8"),
        DeclareLaunchArgument("las2_threads_per_instance", default_value="1"),
        DeclareLaunchArgument("las2_core_affinity", default_value="8/9/10/11/12/13/14/15"),
        DeclareLaunchArgument("ground_height", default_value="auto"),
        DeclareLaunchArgument("model_path", default_value=model),
        # The offline map retains all observations. Missing depth does not contradict a
        # previously measured surface, unlike a rolling map for live obstacle avoidance.
        DeclareLaunchArgument("max_integration_distance_m", default_value="4.0"),
        DeclareLaunchArgument(
            "projective_tsdf_integrator_invalid_depth_decay_factor", default_value="-1.0"),
        *[
            arg for arg in contract["reconstruction_arguments"]()
            if arg.name not in (
                "model_path", "max_integration_distance_m", "las2_instance_count",
                "las2_threads_per_instance", "las2_core_affinity",
                "projective_tsdf_integrator_invalid_depth_decay_factor"
            )
        ],
        OpaqueFunction(function=contract["configure_execution"], kwargs={"offline_mapping": True}),
        OpaqueFunction(function=_setup, args=[contract]),
    ])
