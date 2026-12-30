"""Expand real stereo and navigation launches without connecting to a planner or hardware."""

import json
import os
from pathlib import Path
import runpy
import tempfile

import pytest
import yaml
from ament_index_python import packages
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.utilities import perform_substitutions, visit_all_entities_and_collect_futures
from launch_ros.substitutions import ExecutableInPackage, FindPackageShare

BRINGUP = Path(__file__).resolve().parents[1]
CAMERA = BRINGUP.parent / "camera_io/config"
CPU_SETS = {
    "camera_mpp_publisher": "2",
    "vio_node": "0,1",
    "las2_node": "4",
    "mapping_node": "5",
    "relocalization_node": "4",
    "navigation_bridge_node": "5",
    "scan_planner_node": "5",
    "closed_loop_controller": "5",
    "navigation_global_route": "5",
}
BACKEND = "VIO_BACKEND_CPU"
THREADS = "SPACEMIT_EP_INTRA_THREAD_NUM"
WORKER = "SPACEMIT_EP_INTRA_THREAD_AFFINITY"
SDK_DEFAULT_FLAGS = (
    "VIO_LK_RVV", "VIO_WEAK_SUPPORT", "VIO_RECOVER_BEFORE_RESET", "VIO_RECAPTURE_KEYFRAME",
)

# Capture SCAN parameters without connecting the test to the robot's controller.
SCAN_LAUNCH = """
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    return LaunchDescription([
        Node(package="scan_planner", executable="scan_planner_node"),
        Node(package="scan_planner", executable="closed_loop_controller", parameters=[{
            "cmd_vel": LaunchConfiguration("cmd_vel_topic"),
            "domain": ParameterValue(LaunchConfiguration("dds_domain_id"), value_type=int),
            "gate": ParameterValue(
                LaunchConfiguration("controller_localization_status_topic", default=""),
                value_type=str),
        }]),
    ])
"""

@pytest.fixture
def expand_graph(monkeypatch, tmp_path):
    """Capture executable options where launch would otherwise spawn each process."""
    scan = tmp_path / "scan_planner"
    (scan / "launch").mkdir(parents=True)
    (scan / "launch/real_launch.py").write_text(SCAN_LAUNCH, encoding="utf-8")
    (scan / "config").mkdir()
    (scan / "config/pct.yaml").write_text("/**:\n    ros__parameters: {}\n", encoding="utf-8")
    processes = {}
    missing = set()

    def package_path(name):
        if name in missing:
            raise packages.PackageNotFoundError(name)
        return str(scan if name == "scan_planner" else BRINGUP.parent / name)

    def capture_process(action, context):
        action.process_description.prepare(context, action)
        processes[action.node_executable] = action.process_description

    monkeypatch.setattr(packages, "get_package_share_directory", package_path)
    monkeypatch.setattr(packages, "get_package_prefix", package_path)
    monkeypatch.setattr(FindPackageShare, "find", staticmethod(package_path))
    monkeypatch.setattr(ExecutableInPackage, "perform",
                        lambda self, context: perform_substitutions(context, self.executable))
    monkeypatch.setattr(ExecuteProcess, "execute", capture_process)
    monkeypatch.setattr(tempfile, "tempdir", str(tmp_path))
    for key in (BACKEND, THREADS, WORKER, *SDK_DEFAULT_FLAGS):
        monkeypatch.delenv(key, raising=False)

    def launch_graph(launch="navigation", unavailable=(), **options):
        missing.update(unavailable)
        context = LaunchContext()
        context.launch_configurations.update({
            "visual_map_directory": str(tmp_path),
            "visual_map_is_planning_map": "true",
            "model_path": __file__,
            "tomogram_file": __file__,
            "cosplace_config_file": __file__,
            "cosplace_model_file": __file__,
            "aliked_manifest_file": __file__,
            "launch-prefix": "trace",
            "launch-prefix-filter": "camera_mpp_publisher",
            **options,
        })
        module = runpy.run_path(str(BRINGUP / "launch" / f"{launch}_launch.py"))
        visit_all_entities_and_collect_futures(module["generate_launch_description"](), context)
        return processes

    return launch_graph

def _read_params(process):
    command = process.final_cmd
    params_file = Path(command[command.index("--params-file") + 1])
    # Jazzy serializes vector parameters as Python tuples in its generated file.
    params = next(iter(yaml.full_load(params_file.read_text(encoding="utf-8")).values()))
    return params["ros__parameters"]

def _check_live_vio(params, bridge=True, ingress=True):
    """The tracking defaults apply regardless of the CPU placement profile."""
    assert params["rotation_bridge_enabled"] is bridge
    assert params["separate_stereo_ingress"] is ingress
    assert params["enable_external_propagation"] is False
    assert params["enable_stationary_initialization"] is False

def test_vio_frontend_profiles(expand_graph):
    """Keep distinct detector budgets and use SDK defaults for LK and recovery."""
    contract = runpy.run_path(str(BRINGUP / "launch/vio_las2_mapping_launch.py"))
    for offline in (False, True):
        nodes = contract["reconstruction_node_options"](offline_mapping=offline)
        vio = next(node for node in nodes if node["executable"] == "vio_node")
        env = vio["additional_env"]
        if offline:
            assert env["SPACEMIT_VSLAM_DETECTOR"] == "gftt"
            assert env["SPACEMIT_VSLAM_MAX_FEATURES"] == "512"
        else:
            assert "SPACEMIT_VSLAM_DETECTOR" not in env
            assert "SPACEMIT_VSLAM_MAX_FEATURES" not in env
        assert all(key not in env for key in SDK_DEFAULT_FLAGS)
    for process in expand_graph(profile="saved_map").values():
        assert all(key not in process.final_env for key in SDK_DEFAULT_FLAGS)

@pytest.mark.parametrize("profile", ["local", "saved_map"])
@pytest.mark.parametrize("enabled", [False, True])
def test_go2_navigation_affinity(expand_graph, profile, enabled):
    """Keep CPU and EP settings local to live navigation processes."""
    processes = expand_graph(profile=profile, go2_cpu_affinity=str(enabled).lower(),
                             enable_screen="true")
    expected_nodes = set(CPU_SETS)
    if profile == "local":
        expected_nodes -= {"relocalization_node", "navigation_global_route"}
    assert processes.keys() == expected_nodes
    for name, process in processes.items():
        expected = ["trace"] if name == "camera_mpp_publisher" else []
        if enabled:
            expected = ["taskset", "-c", CPU_SETS[name]]
        assert process.final_cmd[:len(expected) + 1] == [*expected, name]
        env = process.final_env
        assert env.get(BACKEND) == ("1" if enabled and name == "vio_node" else None)
        pin_relocalizer = enabled and name == "relocalization_node"
        assert env.get(THREADS) == ("1" if pin_relocalizer else None)
        assert env.get(WORKER) == ("10" if pin_relocalizer else None)

    _check_live_vio(_read_params(processes["vio_node"]))
    las2 = _read_params(processes["las2_node"])
    assert las2["publish_preview"] is True
    assert las2["core_count"] == (1 if enabled else 2)
    assert las2["threads_per_instance"] == (2 if enabled else 4)
    assert las2["core_affinity"] == ("8;9" if enabled else "8;9;10;11/12;13;14;15")
    control = _read_params(processes["closed_loop_controller"])
    assert control["cmd_vel"] == "/navigation/cmd_vel"
    assert control["gate"] == ("/navigation/localization_state" if profile == "saved_map" else "")

def test_site_planning_config_and_headless_preview(expand_graph, tmp_path):
    """Use the selected site's planning parameters even when the display is off."""
    config = tmp_path / "site.yaml"
    config.write_text("pct_global_planner:\n    ros__parameters:\n"
                      "        surface_adjacency: true\n", encoding="utf-8")
    processes = expand_graph(
        profile="saved_map", pct_config_file=str(config), enable_screen="false",
        publish_las2_preview="true", las2_preview_visualization="disparity",
        las2_preview_disparity_max="64.0", cmd_vel_topic="/cmd_vel",
    )
    planner = processes["navigation_global_route"]
    command = planner.final_cmd
    assert command[command.index("--params-file") + 1] == str(config)
    assert str(tmp_path / "scan_planner/config/pct.yaml") not in command
    assert _read_params(processes["closed_loop_controller"])["cmd_vel"] == "/cmd_vel"
    las2 = _read_params(processes["las2_node"])
    assert las2["publish_preview"] is True
    assert las2["preview_visualization"] == "disparity"
    assert las2["preview_disparity_max"] == 64.0

def test_missing_site_planning_config(expand_graph, tmp_path):
    """Never silently substitute SDK parameters for an explicitly requested site."""
    with pytest.raises(ValueError, match="pct_config_file"):
        expand_graph(profile="saved_map", pct_config_file=str(tmp_path / "absent.yaml"))

@pytest.mark.parametrize("bridge,ingress", [(True, False), (False, True), (False, False)])
def test_go2_affinity_preserves_vio_overrides(expand_graph, bridge, ingress):
    processes = expand_graph(go2_cpu_affinity="true",
                             rotation_bridge_enabled=str(bridge).lower(),
                             separate_stereo_ingress=str(ingress).lower())
    vio = processes["vio_node"]
    _check_live_vio(_read_params(vio), bridge, ingress)
    assert vio.final_env[BACKEND] == "1"

@pytest.mark.parametrize("launch", ["vio_record", "vio_session"])
@pytest.mark.parametrize("overrides", [{}, {"rotation_bridge_enabled": "false",
                                           "separate_stereo_ingress": "false"}])
def test_live_vio_snapshot(expand_graph, monkeypatch, tmp_path, launch, overrides):
    """The YAML snapshot must contain the same typed values passed to the live node."""
    directory = tmp_path / "capture"
    if launch == "vio_record":
        processes = expand_graph(launch, session_directory=str(directory), **overrides)
    else:
        directory.mkdir()
        monkeypatch.setenv("SPACEMIT_ROBOT_VIO_SESSION_DIR", str(directory))
        (directory / "session.json").write_text('{"record": false}', encoding="utf-8")
        (directory / "launch-options.json").write_text(
            json.dumps({"model_path": __file__, **overrides}), encoding="utf-8")
        processes = expand_graph(launch)
    snapshot = yaml.safe_load((directory / "vio_parameters.yaml").read_text(encoding="utf-8"))
    for params in (snapshot, _read_params(processes["vio_node"])):
        _check_live_vio(params, bridge=not overrides, ingress=not overrides)

@pytest.fixture
def replay_session(tmp_path):
    """Minimal recording metadata required before any frame is decoded."""
    session = tmp_path / "session"
    session.mkdir()
    for name in ("camera0.mkv", "vio_frames.csv", "vio_frames.csv.summary.json", "manifest.json"):
        (session / name).touch()
    (session / "camera0_timestamps.txt").write_text("timestamp_ns\n1\n", encoding="utf-8")
    (session / "calibration.yaml").write_bytes((CAMERA / "0.yaml").read_bytes())
    camera = json.loads((CAMERA / "usb_stereo_4000x1200.json").read_text(encoding="utf-8"))
    (session / "camera.json").write_text(json.dumps(camera), encoding="utf-8")
    return str(session)

def test_replay_ignores_go2_affinity(expand_graph, replay_session, tmp_path):
    processes = expand_graph(source="replay", go2_cpu_affinity="true",
                             session_directory=replay_session,
                             output_directory=str(tmp_path / "out"))
    assert "session_replay_publisher" in processes and "camera_mpp_publisher" not in processes
    for process in processes.values():
        assert "taskset" not in process.final_cmd
        assert BACKEND not in process.final_env
    assert "VIO_LK_RVV" not in processes["vio_node"].final_env
    vio = _read_params(processes["vio_node"])
    assert vio["rotation_bridge_enabled"] is False
    assert vio["separate_stereo_ingress"] is False
    assert _read_params(processes["las2_node"])["core_count"] == 2
    assert _read_params(processes["navigation_bridge_node"])["depth_topic"] == (
        "/replay/las2/depth_desc"
    )

@pytest.mark.parametrize("settings", [
    {"use_imu": True},
    {"use_imu": True, "rotation_bridge_enabled": False},
    {"use_imu": True, "rotation_bridge_enabled": True, "separate_stereo_ingress": True},
])
def test_replay_preserves_order_for_old_and_new_recordings(
        expand_graph, replay_session, tmp_path, settings):
    """A live profile cannot enable frame replacement on strict replay."""
    saved = Path(replay_session) / "vio_parameters.yaml"
    saved.write_text(yaml.safe_dump(settings), encoding="utf-8")
    output = tmp_path / "out"
    processes = expand_graph("vio_replay", session_directory=replay_session,
                             output_directory=str(output))
    assert yaml.safe_load(saved.read_text(encoding="utf-8")) == settings
    snapshot = yaml.safe_load((output / "vio_parameters.yaml").read_text(encoding="utf-8"))
    for params in (snapshot, _read_params(processes["vio_node"])):
        assert params["rotation_bridge_enabled"] is False
        assert params["separate_stereo_ingress"] is False
        assert params["replay_ack_topic"] == "/replay/vio/ack"

@pytest.mark.parametrize("respawn", [False, True])
def test_replay_rotation_and_pacing(expand_graph, replay_session, tmp_path, respawn):
    processes = expand_graph("vio_replay", session_directory=replay_session,
                             output_directory=str(tmp_path / "out"), replay_speed="0.5",
                             replay_realtime="true", vio_respawn=str(respawn).lower())
    assert _read_params(processes["vio_node"])["rotate_frame_record"] is respawn
    assert _read_params(processes["session_replay_publisher"])["replay_speed"] == 0.5
    assert set(processes) == {"session_replay_publisher", "vio_node"}

def test_replay_headless_rtsp(expand_graph, replay_session, tmp_path):
    processes = expand_graph("vio_replay", session_directory=replay_session,
                             output_directory=str(tmp_path / "out"), enable_esdf_rtsp="true",
                             rtsp_backend="rtsp_preview")
    assert "rtsp_preview_node" in processes
    display = _read_params(processes["mapping_node"])
    assert display["headless_render"] and display["publish_render_output"]

def test_record_depth_without_vio(expand_graph, tmp_path):
    processes = expand_graph("vio_record", session_directory=str(tmp_path / "out"),
                             enable_vio="false")
    assert "vio_node" not in processes
    assert _read_params(processes["las2_node"])["pose_gate_topic"] == ""

@pytest.mark.parametrize("package", ["navigation_bridge", "scan_planner", "pct_global_planner"])
def test_missing_navigation_package(expand_graph, package):
    with pytest.raises(RuntimeError, match=package):
        expand_graph(unavailable=[package], profile="saved_map")

def test_bridge_without_planning(expand_graph):
    processes = expand_graph("vio_las2_navigation_bridge",
                             unavailable=["scan_planner", "pct_global_planner"])
    assert set(processes) == {
        "camera_mpp_publisher", "las2_node", "vio_node", "navigation_bridge_node",
    }
    _check_live_vio(_read_params(processes["vio_node"]))

@pytest.mark.parametrize("video", [False, True])
def test_navigation_site_loads_one_map(expand_graph, tmp_path, video):
    """The saved visual map, calibration, alignment and planner must use the same site."""
    site = tmp_path / "warehouse"
    (site / "visual").mkdir(parents=True)
    (site / "visual/map.bin").touch()
    (site / "planning").mkdir()
    (site / "planning/nav_map.npz").touch()
    (site / "calibration.yaml").touch()
    config = json.loads((CAMERA / "usb_stereo_4000x1200.json").read_text(encoding="utf-8"))
    for side in ("left", "right"):
        config["streams"][side]["topic"] = f"/stereo/{side}"
        config["streams"][side]["output"] = {"width": 960, "height": 600}
    (site / "camera.json").write_text(json.dumps(config), encoding="utf-8")
    (site / "map_from_visual_map.json").write_text(json.dumps({
        "map_from_visual_map": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    }), encoding="utf-8")
    processes = expand_graph(
        site_directory=str(site), visual_map_directory="", tomogram_file="",
        visual_map_is_planning_map="false", input_file=__file__ if video else "",
    )
    camera = _read_params(processes["camera_mpp_publisher"])
    assert camera["config_file"] == str(site / "camera.json")
    if video:
        assert camera["input_file"] == str(Path(__file__).resolve())
        assert camera["file_packet_reader"] == "libavformat"
    vio = _read_params(processes["vio_node"])
    assert vio["calibration_file"] == str(site / "calibration.yaml")
    location = _read_params(processes["relocalization_node"])
    for node in (vio, location):
        assert (node["image_width"], node["image_height"]) == (960, 600)
        assert (node["left_topic"], node["right_topic"]) == ("/stereo/left", "/stereo/right")
    assert location["map_directory"] == str(site / "visual")
    assert location["calibration_file"] == str(site / "calibration.yaml")
    assert str(site / "planning/nav_map.npz") in Path(
        processes["navigation_global_route"].final_cmd[-1]).read_text(encoding="utf-8")

def test_incomplete_site_is_not_a_navigation_map(expand_graph, tmp_path):
    """A partial mapping pass must never select the local-only profile."""
    site = tmp_path / "partial"
    site.mkdir()
    (site / "calibration.yaml").touch()
    (site / "camera.json").write_bytes((CAMERA / "usb_stereo_4000x1200.json").read_bytes())
    (site / "visual").mkdir()
    with pytest.raises(ValueError, match=r"Missing CosPlace \+ ALIKED map"):
        expand_graph(site_directory=str(site), visual_map_is_planning_map="false")
    (site / "visual/map.bin").touch()
    with pytest.raises(ValueError, match="map_from_visual_map_file"):
        expand_graph(site_directory=str(site), visual_map_is_planning_map="false")

def test_saved_map_requires_explicit_registration(expand_graph):
    with pytest.raises(ValueError, match="map_from_visual_map_file"):
        expand_graph(profile="saved_map", visual_map_is_planning_map="false")

@pytest.mark.parametrize("launch", ["vio_las2_mapping", "navigation", "vio_replay"])
def test_native_vio_model_isolation(expand_graph, monkeypatch, launch, replay_session, tmp_path):
    """Only native VIO must ignore the standalone SDK's model lookup settings."""
    inherited = {
        "SPACEMIT_COSPLACE_CONFIG": "external.yaml",
        "SPACEMIT_COSPLACE_MODEL": "external.onnx",
        "SPACEMIT_LEARNED_MANIFEST": "external.json",
        "SPACEMIT_VSLAM_MODEL_DIR": "/external",
    }
    for key, value in inherited.items():
        monkeypatch.setenv(key, value)
    if launch == "vio_replay":
        options = {"session_directory": replay_session, "output_directory": str(tmp_path / "out")}
    elif launch == "navigation":
        options = {"profile": "saved_map"}
    else:
        options = {"slam_enabled": "true"}
    processes = expand_graph(launch, **options)
    native = processes["vio_node"].final_env
    for key, value in inherited.items():
        assert native[key] == ("/dev/null" if key == "SPACEMIT_VSLAM_MODEL_DIR" else "")
        assert os.environ[key] == value
    if launch == "navigation":
        relocalizer = processes["relocalization_node"]
        assert all(relocalizer.final_env[key] == value for key, value in inherited.items())
        params = _read_params(relocalizer)
        for name in ("cosplace_config_file", "cosplace_model_file", "aliked_manifest_file"):
            assert params[name] == str(Path(__file__).resolve())

@pytest.mark.parametrize("option", ["slam_map_save_directory", "slam_map_load_directory"])
def test_live_visual_map_uses_localization_models(expand_graph, tmp_path, option):
    """Live map I/O honors the same explicit models as the offline builder."""
    processes = expand_graph("vio_las2_mapping", slam_enabled="true",
                             **{option: str(tmp_path / "visual")})
    environment = processes["vio_node"].final_env
    for key in ("SPACEMIT_COSPLACE_CONFIG", "SPACEMIT_COSPLACE_MODEL",
                "SPACEMIT_LEARNED_MANIFEST"):
        assert environment[key] == str(Path(__file__).resolve())

@pytest.mark.parametrize("option", ["slam_map_save_directory", "slam_map_load_directory"])
def test_native_live_snapshot(expand_graph, tmp_path, monkeypatch, option):
    """Only live SDK snapshot sessions may use the native model search path."""
    monkeypatch.setenv("SPACEMIT_VSLAM_MODEL_DIR", "/existing/models")
    graph = expand_graph(
        "vio_las2_mapping", slam_enabled="true", cosplace_config_file="",
        cosplace_model_file="", aliked_manifest_file="", **{option: str(tmp_path / "map")})
    assert graph["vio_node"].final_env["SPACEMIT_VSLAM_MODEL_DIR"] == "/existing/models"

def test_live_snapshot_rejects_invalid_explicit_models(expand_graph, tmp_path):
    """An invalid explicit model path must not trigger an ORB fallback."""
    with pytest.raises(ValueError, match="cosplace_config_file"):
        expand_graph(
            "vio_las2_mapping", slam_enabled="true",
            slam_map_save_directory=str(tmp_path / "map"),
            cosplace_config_file=str(tmp_path / "missing.yaml")
        )

@pytest.mark.parametrize("domain", [None, "201"])
def test_planner_inherits_ros_domain(expand_graph, monkeypatch, domain):
    """The standard and standalone planner launches share the caller's domain by default."""
    if domain is None:
        monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    else:
        monkeypatch.setenv("ROS_DOMAIN_ID", domain)
    expected = domain or "0"
    processes = expand_graph(profile="local")
    assert _read_params(processes["closed_loop_controller"])["domain"] == int(expected)

    planner = BRINGUP.parents[1] / "modules/go2_navigation/src/local/scan_planner/plan_manage"
    module = runpy.run_path(str(planner / "launch/real_launch.py"))
    actions = module["generate_launch_description"]().entities
    argument = next(action for action in actions if isinstance(action, DeclareLaunchArgument)
                    and action.name == "dds_domain_id")
    context = LaunchContext()
    argument.execute(context)
    assert context.launch_configurations["dds_domain_id"] == expected
    context.launch_configurations["dds_domain_id"] = "17"
    argument.execute(context)
    assert context.launch_configurations["dds_domain_id"] == "17"

def test_saved_map_rejects_missing_model(expand_graph):
    with pytest.raises(ValueError, match="cosplace_model_file"):
        expand_graph(profile="saved_map", cosplace_model_file="")

def test_saved_map_requires_learned_models(expand_graph):
    with pytest.raises(ValueError, match="cosplace_config_file"):
        expand_graph(profile="saved_map", cosplace_config_file="",
                     cosplace_model_file="", aliked_manifest_file="")

def test_live_desktop_without_navigation_or_streaming(expand_graph):
    processes = expand_graph(
        "vio_las2_mapping", desktop_viewer_enabled="true",
        unavailable=["scan_planner", "pct_global_planner", "navigation_bridge",
                     "mpp_rtsp", "rtsp_preview"],
    )
    assert set(processes) == {
        "camera_mpp_publisher", "las2_node", "vio_node", "mapping_node", "mapping_desktop_viewer",
    }
    vio = _read_params(processes["vio_node"])
    _check_live_vio(vio)
    assert vio["propagation_max_age_ms"] == 200.0
    assert _read_params(processes["las2_node"])["left_crop_x"] == 2080

@pytest.mark.parametrize("launch", ["vio_las2_mapping", "stereo_las2_rtsp"])
@pytest.mark.parametrize("installed", ["mpp_rtsp", "rtsp_preview"])
def test_rtsp_backend(expand_graph, launch, installed):
    unavailable = [] if installed == "mpp_rtsp" else ["mpp_rtsp"]
    processes = expand_graph(launch, unavailable=unavailable, enable_rtsp="true")
    params = _read_params(processes[f"{installed}_node"])
    assert ("overlay_enabled" in params) == (installed == "mpp_rtsp")

def test_reconstruction_session_inherits_ros_domain(monkeypatch):
    """The video profile must keep the existing ROS graph unless explicitly overridden."""
    scripts = BRINGUP / "scripts"
    monkeypatch.syspath_prepend(str(scripts))
    resolve = runpy.run_path(str(scripts / "reconstruction_video_config.py"))["_resolve_ros_domain"]
    template = BRINGUP / "config/reconstruction_video_example.json"
    profile = json.loads(template.read_text(encoding="utf-8"))
    monkeypatch.delenv("ROS_DOMAIN_ID", raising=False)
    assert resolve(profile) == 0
    monkeypatch.setenv("ROS_DOMAIN_ID", "17")
    assert resolve(profile) == 17
    assert resolve({"ros_domain_id": 0}) == 0
    monkeypatch.setenv("ROS_DOMAIN_ID", "233")
    with pytest.raises(ValueError, match="domain_id"):
        resolve(profile)
    assert resolve({"ros_domain_id": 23}) == 23
