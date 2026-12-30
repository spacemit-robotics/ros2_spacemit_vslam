"""Exercise offline mapping hand-offs without video hardware or a running ROS graph."""

import csv
import importlib
import json
from pathlib import Path
import runpy
import shutil

import numpy as np
import pytest
import yaml

BRINGUP = Path(__file__).resolve().parents[1]
CAMERA = BRINGUP.parent / "camera_io/config"
PCT = BRINGUP.parents[1] / "modules/go2_navigation/src/global/pct_global_planner"
START_NS = 1_000_000_000
PERIOD_NS = 20_000_000

@pytest.fixture
def pipeline(monkeypatch):
    """Prefer a built host PCT, allowing pure Python checks in a source checkout."""
    try:
        importlib.import_module("pct_global_planner")
    except ImportError:
        if not PCT.is_dir():
            pytest.skip("Requires the Go2 navigation module")
        monkeypatch.syspath_prepend(str(PCT))
    return runpy.run_path(str(BRINGUP / "scripts/offline_pgo_map.py"))

def write_json(path, **fields):
    """Write fixture fields to a UTF-8 JSON file at the given path."""
    path.write_text(json.dumps(fields), encoding="utf-8")

@pytest.fixture
def indexed_site(tmp_path, pipeline):
    """Create a synthetic index where only the middle exposures have IMU coverage."""
    video = tmp_path / "recording.mp4"
    video.touch()
    site = pipeline["MappingSite"](
        video, tmp_path / "site", CAMERA / "usb_stereo_4000x1200.json",
        CAMERA / "0.yaml", CAMERA / "0.yaml", 0)
    site.configure_replay(16)
    write_json(
        site.index / "replay_summary.json", complete=True, indexed=True, camera_frames=6,
        first_imu_ns=START_NS + PERIOD_NS, last_imu_ns=START_NS + 4 * PERIOD_NS,
        imu_samples=40, timeshift_cam_imu_ns=0
    )
    rows = [f"{i} {START_NS + i * PERIOD_NS} {i * 20000} 1024 ok\n" for i in range(6)]
    (site.index / "timestamps.txt").write_text(
        "frame_index timestamp_ns source_pts_us packet_size status\n" + "".join(rows),
        encoding="utf-8")
    site.prepare_slam()
    return site

def record_poses(site):
    """Simulate replay receipts and an estimator prediction skipped by the mapper."""
    write_json(
        site.source / "replay_summary.json", complete=True, camera_frames=6,
        targets=4, acknowledged=4
    )
    write_json(site.source / "vio_dma_audit.json", clean=True)
    stamps = [t for _, t in site.targets]
    for name in ("vio_frames", "slam_live"):
        rows = [f"{i},{t},{t},ok,{i},0,0,0,0,0,1,1.0\n" for i, t in site.targets
                if name == "vio_frames" or i != 3]
        (site.source / f"{name}.csv").write_text(
            "# world_frame=vio_world\nsource_frame_index,image_timestamp_ns,"
            "estimate_timestamp_ns,status,tx,ty,tz,qx,qy,qz,qw,track_duration_ms\n" +
            "".join(rows), encoding="utf-8")
        write_json(
            site.source / f"{name}.csv.summary.json", written=len(rows),
            dropped=0, write_failed=False
        )
    site.visual.mkdir()
    (site.visual / "slam_poses.csv").write_text(
        "timestamp_ns,tx,ty,tz,qx,qy,qz,qw\n"
        f"{stamps[0]},0,0,0,0,0,0,1\n{stamps[-1]},6,0,0,0,0,0,1\n", encoding="utf-8")
    write_json(
        site.visual / "slam_save_summary.json", success=True, world_epoch=1,
        mapping_failures=0, tracked_frames=4, pose_count=2, gravity_timestamp_ns=stamps[0],
        gravity_rig=[0, -9.81, 0], keyframe_stamps_ns=[stamps[0], stamps[-1]],
        **{
            "mapping.dropped": 0, "mapping.submitted": 2, "mapping.integrated": 2,
            "mapping.verified_loop_count": 1, "mapping.optimization_count": 1
        }
    )

def test_trajectory_checkpoint_and_resume(indexed_site, tmp_path, pipeline):
    site = indexed_site
    assert site.fps == 50
    assert [i for i, _ in site.targets] == [1, 2, 3, 4]
    assert site.camera["buffers"]["max_exported_pairs"] == 16
    record_poses(site)
    site.prepare_fusion()
    site.save_trajectory()
    assert not (site.root / "map_from_visual_map.json").exists()
    assert [i for i, _ in site.fusion] == [1, 2, 4]
    assert np.allclose(site.transform[:3, :3] @ [0, -1, 0], [0, 0, -1])
    poses = np.loadtxt(site.root / "trajectory.csv", delimiter=",", skiprows=1)
    assert np.allclose(poses[:, 1], [0, 2, 6])
    resumed = pipeline["MappingSite"](site.video, tmp_path / "resumed", "", "", "", 0, site.root)
    resumed.configure_replay(8)
    resumed.reuse_trajectory()
    resumed.select_localization_poses()
    assert resumed.fusion == site.fusion
    with (resumed.visual / "keyframes.csv").open(encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert [int(row["timestamp_ns"]) for row in rows] == [t for _, t in site.targets[::3]]
    assert all(float(row["qw"]) == pytest.approx(1) for row in rows)
    with pytest.raises(ValueError, match="overwrite"):
        pipeline["MappingSite"](site.video, site.root, "", "", "", 0, site.root)
    other = tmp_path / "other.mp4"
    other.touch()
    with pytest.raises(ValueError, match="different recording"):
        pipeline["MappingSite"](other, tmp_path / "wrong", "", "", "", 0, site.root)

@pytest.mark.parametrize("missing", [True, False])
def test_incomplete_keyframe_history(indexed_site, missing):
    """A culled pose must not disappear silently when the node publishes an invalid summary."""
    site = indexed_site
    record_poses(site)
    site.prepare_fusion()
    path = site.visual / "slam_save_summary.json"
    summary = json.loads(path.read_text(encoding="utf-8"))
    summary["mapping.submitted"] = summary["mapping.integrated"] = 3
    if missing:
        del summary["keyframe_stamps_ns"]
    write_json(path, **summary)
    with pytest.raises(ValueError, match="Incomplete keyframe admission history"):
        site.save_trajectory()
    assert not (site.root / "trajectory.json").exists()
    with pytest.raises(ValueError, match="Incomplete keyframe admission history"):
        site.select_localization_poses()

def test_unculled_legacy_checkpoint(indexed_site):
    """Older summaries can omit admission times when every submitted pose survived."""
    site = indexed_site
    record_poses(site)
    path = site.visual / "slam_save_summary.json"
    summary = json.loads(path.read_text(encoding="utf-8"))
    del summary["keyframe_stamps_ns"]
    write_json(path, **summary)
    site.prepare_fusion()
    site.save_trajectory()
    assert (site.root / "trajectory.json").is_file()
    assert not (site.visual / "keyframes.csv").exists()
    site.select_localization_poses()
    assert site.stats["admitted_keyframes"] == 2

def test_long_recording_preserves_final_anchors(indexed_site, pipeline):
    """A long admission history must not truncate the trajectory or drop optimized poses."""
    site = indexed_site
    site.visual.mkdir()
    count = pipeline["MAX_LOCALIZATION_VIEWS"] + 250
    stamps = [START_NS + i * PERIOD_NS for i in range(count)]
    site.fusion = list(enumerate(stamps))
    site.transform = np.eye(4)
    retained = [0, 133, 287, count - 1]
    header = "timestamp_ns,tx,ty,tz,qx,qy,qz,qw\n"
    rows = [f"{stamp},{i},0,0,0,0,0,1\n" for i, stamp in enumerate(stamps)]
    trajectory = header + "".join(rows)
    (site.root / "trajectory.csv").write_text(trajectory, encoding="utf-8")
    (site.visual / "slam_poses.csv").write_text(
        header + "".join(rows[i] for i in retained), encoding="utf-8")
    write_json(site.visual / "slam_save_summary.json", keyframe_stamps_ns=stamps)
    site.select_localization_poses()
    selected = pipeline["_csv"](site.visual / "keyframes.csv")
    chosen = [int(row["timestamp_ns"]) for row in selected]
    assert len(chosen) == pipeline["MAX_LOCALIZATION_VIEWS"]
    assert chosen == sorted(set(chosen))
    assert all(stamps[i] in chosen for i in retained)
    assert site.stats["admitted_keyframes"] == count
    assert (site.root / "trajectory.csv").read_text(encoding="utf-8") == trajectory

@pytest.mark.parametrize("problem", ["world_epoch", "mapping.dropped", "missing_ack", "gravity"])
def test_reject_incomplete_reconstruction(indexed_site, problem):
    site = indexed_site
    record_poses(site)
    path = site.visual / "slam_save_summary.json"
    summary = json.loads(path.read_text())
    if problem == "missing_ack":
        write_json(
            site.source / "replay_summary.json", complete=True, camera_frames=6,
            targets=4, acknowledged=3
        )
    elif problem == "gravity":
        summary["gravity_rig"] = [0, 0, 0]
    else:
        summary[problem] = 2
    write_json(path, **summary)
    with pytest.raises(ValueError):
        site.prepare_fusion()
    assert not (site.root / "trajectory.csv").exists()

def test_pcd_to_navigation_site(indexed_site):
    """Run the actual CPU tomography and native planner on a flat sampled floor."""
    pytest.importorskip("pct_global_planner._native")
    from pct_global_planner.generate_tomogram import TomographyConfig, generate, read_pcd

    site = indexed_site
    record_poses(site)
    site.prepare_fusion()
    site.select_localization_poses()
    (site.visual / "map.bin").write_bytes(b"fixture")
    count = len(site.fusion)
    write_json(
        site.planning / "replay_summary.json", complete=True, camera_frames=6,
        targets=count, acknowledged=count, completion_received=True
    )
    write_json(
        site.planning / "las2_summary.json", complete=True, complete_sent=True,
        outstanding=0, accepted=count, dispatched=count, published=count, acknowledged=count
    )
    assert not site.fusion_outputs_ready()
    cells = np.arange(-2., 2., 0.04)
    x, y = np.meshgrid(cells, cells)
    points = np.stack((x, y, np.full_like(x, -0.5)), axis=-1).reshape(-1, 3)
    with (site.planning / "map.pcd").open("wb") as stream:
        header = (
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA binary\n"
        )
        stream.write(header.encode("ascii"))
        points.astype("<f4").tofile(stream)
    assert site.fusion_outputs_ready()
    site.check_fusion()
    config = TomographyConfig(ground_height=site.slicing_base("auto"))
    payload = generate(read_pcd(site.planning / "map.pcd"), config, "map")
    np.savez_compressed(site.planning / "nav_map.npz", **payload)
    site.finish()
    completion = json.loads((site.root / "map_from_visual_map.json").read_text())
    assert completion["mapping"]["traversable_cells"] > 0
    assert completion["mapping"]["floor_height_m"] == pytest.approx(-0.5)
    assert (site.root / "display/map_keyframes.csv").is_file()
    pct = yaml.safe_load((site.planning / "pct.yaml").read_text())
    assert pct["pct_global_planner"]["ros__parameters"]["goal_use_map_height"] is True

def prepare_offline_launch(site, target, monkeypatch, **arguments):
    """Resolve real node parameters and return callbacks without starting K3 processes."""
    pytest.importorskip("launch_ros")
    from ament_index_python import packages
    from launch import LaunchContext
    from launch.actions import LogInfo
    from launch.utilities import perform_substitutions
    from launch_ros.substitutions import ExecutableInPackage
    from launch_ros.utilities import evaluate_parameters, normalize_parameters

    manifest = target.parent / "aliked_manifest.json"
    tensor = target.parent / "tensor.onnx"
    tensor.touch()
    write_json(manifest, las2=tensor.name)
    context = LaunchContext()
    context.launch_configurations.update({
        "input_file": str(site.video), "site_directory": str(target),
        "cosplace_config_file": __file__, "cosplace_model_file": __file__,
        "model_path": __file__, "aliked_manifest_file": str(manifest),
        **arguments,
    })
    monkeypatch.setattr(packages, "get_package_prefix", lambda name: str(target.parent))
    monkeypatch.setattr(packages, "get_package_share_directory",
                        lambda name: str(BRINGUP.parent / name))
    monkeypatch.setattr(ExecutableInPackage, "perform",
                        lambda self, ctx: perform_substitutions(ctx, self.executable))
    module = runpy.run_path(str(BRINGUP / "launch/offline_pgo_mapping_launch.py"))
    callbacks = []
    nodes = {}

    def after_exit(node, callback):
        callbacks.append(callback)
        return LogInfo(msg="test exit handler")

    def capture_node(**options):
        params = evaluate_parameters(context, normalize_parameters(options["parameters"]))
        nodes[options["executable"]] = params[0]
        if options["executable"] == "vio_node":
            env = options["additional_env"]
            assert env["SPACEMIT_VSLAM_DETECTOR"] == "gftt"
            assert env["SPACEMIT_VSLAM_MAX_FEATURES"] == "512"
            assert env["SPACEMIT_VSLAM_MODEL_DIR"] == str(target / "visual/pose_graph")
            for key in ("SPACEMIT_LEARNED_MANIFEST", "SPACEMIT_COSPLACE_MODEL",
                        "SPACEMIT_COSPLACE_CONFIG"):
                assert env[key] == ""
        return LogInfo(msg=options["executable"])

    monkeypatch.setitem(module["_setup"].__globals__, "_on_exit", after_exit)
    monkeypatch.setitem(module["_setup"].__globals__, "Node", capture_node)
    for action in module["generate_launch_description"]().entities:
        for result in action.visit(context) or []:
            if type(result).__name__ == "SetLaunchConfiguration":
                result.visit(context)
    return nodes, callbacks

def test_trajectory_only_allows_non_las2_crops(indexed_site, tmp_path, monkeypatch):
    """VIO can use smaller paired crops, but LAS2 must reject them before depth replay."""
    site = indexed_site
    for eye in ("left", "right"):
        site.camera["streams"][eye]["crop"].update(width=1600, height=1000)
    site.configure_replay(16)
    target = tmp_path / "vio_only"
    nodes, callbacks = prepare_offline_launch(
        site, target, monkeypatch, stop_after_trajectory="true", enable_las2="false",
        left_eye_side="config", camera_config_file=str(site.camera_file))
    shutil.copytree(site.index, target / "source/index", dirs_exist_ok=True)
    callbacks[0]()
    assert "vio_node" in nodes
    callbacks[1]()
    record_poses(site)
    shutil.copytree(site.source, target / "source", dirs_exist_ok=True)
    shutil.copytree(site.visual, target / "visual", dirs_exist_ok=True)
    callbacks[2]()
    assert (target / "trajectory.json").is_file()
    assert "las2_node" not in nodes
    resumed = tmp_path / "depth"
    nodes, callbacks = prepare_offline_launch(
        site, resumed, monkeypatch, trajectory_site=str(target))
    (resumed / "visual/map.bin").write_bytes(b"fixture")
    with pytest.raises(ValueError, match="Invalid camera layout"):
        callbacks[0]()
    assert "las2_node" not in nodes

def test_trajectory_launch_waits_for_slam_exit(indexed_site, tmp_path, monkeypatch):
    """Do not start depth fusion or announce a checkpoint before the VIO writer closes."""
    site = indexed_site
    target = tmp_path / "checkpoint"
    monkeypatch.setenv("SPACEMIT_LEARNED_MANIFEST", "/existing/models/aliked_manifest.json")
    nodes, callbacks = prepare_offline_launch(
        site, target, monkeypatch, stop_after_trajectory="true",
        model_path=str(tmp_path / "absent.onnx"), cosplace_config_file="",
        cosplace_model_file="", aliked_manifest_file="")
    assert list(nodes) == ["session_replay_publisher"]
    assert nodes["session_replay_publisher"]["input_file"] == str(site.video)
    shutil.copytree(site.index, target / "source/index", dirs_exist_ok=True)
    callbacks[0]()  # Index complete.
    vio = nodes["vio_node"]
    assert vio["slam_trajectory_only"] and vio["slam_sync_mode"]
    assert vio["asynchronous_processing"]
    assert not vio["enable_stationary_initialization"]
    assert "slam_aliked_manifest" not in vio
    assert vio["replay_manifest"] == str(target / "source/targets.csv")
    assert vio["camera_fps"] == 50
    callbacks[1]()  # Producer drained, the VIO node still owns the output.
    assert not (target / "trajectory.json").exists()
    record_poses(site)
    shutil.copytree(site.source, target / "source", dirs_exist_ok=True)
    shutil.copytree(site.visual, target / "visual", dirs_exist_ok=True)
    callbacks[2]()  # VIO exited successfully.
    assert (target / "trajectory.json").is_file()
    assert not (target / "map_from_visual_map.json").exists()
    assert "las2_node" not in nodes
    assert "aliked_pairs" not in json.loads((target / "trajectory.json").read_text())["mapping"]

@pytest.mark.parametrize("problem, message", [
    ("missing_manifest", "aliked_manifest_file"),
    ("missing_tensor", "Missing tensor LAS2"),
    ("shared_model", "different LAS2 models"),
])
def test_model_error_leaves_a_resumable_trajectory(
        indexed_site, tmp_path, monkeypatch, problem, message):
    """A model failure after VIO must leave the optimized trajectory usable."""
    site = indexed_site
    target = tmp_path / "first_attempt"
    manifest = tmp_path / "invalid.json"
    if problem == "missing_tensor":
        write_json(manifest, las2="absent.onnx")
    elif problem == "shared_model":
        (tmp_path / "alias.onnx").symlink_to(Path(__file__).resolve())
        write_json(manifest, las2="alias.onnx")
    nodes, callbacks = prepare_offline_launch(
        site, target, monkeypatch, aliked_manifest_file=str(manifest))
    shutil.copytree(site.index, target / "source/index", dirs_exist_ok=True)
    callbacks[0]()
    callbacks[1]()
    record_poses(site)
    shutil.copytree(site.source, target / "source", dirs_exist_ok=True)
    shutil.copytree(site.visual, target / "visual", dirs_exist_ok=True)
    with pytest.raises(ValueError, match=message):
        callbacks[2]()
    assert (target / "trajectory.json").is_file()
    assert not (target / "map_from_visual_map.json").exists()
    assert "las2_node" not in nodes
    resumed = tmp_path / "resumed"
    nodes, _ = prepare_offline_launch(site, resumed, monkeypatch, trajectory_site=str(target))
    assert not nodes
    assert (resumed / "trajectory.csv").read_bytes() == (target / "trajectory.csv").read_bytes()
    assert (resumed / "visual/keyframes.csv").is_file()

def test_full_launch_uses_one_frozen_trajectory(indexed_site, tmp_path, monkeypatch):
    """The localization builder and depth pass must share a completed trajectory."""
    site = indexed_site
    target = tmp_path / "full"
    nodes, callbacks = prepare_offline_launch(site, target, monkeypatch)
    shutil.copytree(site.index, target / "source/index", dirs_exist_ok=True)
    callbacks[0]()
    callbacks[1]()
    record_poses(site)
    shutil.copytree(site.source, target / "source", dirs_exist_ok=True)
    shutil.copytree(site.visual, target / "visual", dirs_exist_ok=True)
    callbacks[2]()
    trajectory = target / "trajectory.csv"
    frozen = trajectory.read_bytes()
    assert (target / "trajectory.json").is_file()
    assert (target / "visual/keyframes.csv").is_file()
    assert "las2_node" not in nodes
    with pytest.raises(ValueError, match="map export did not complete"):
        callbacks[3]()
    assert "mapping_node" not in nodes
    (target / "visual/map.bin").write_bytes(b"fixture")
    callbacks[3]()
    assert nodes["session_replay_publisher"]["replay_pose_file"] == str(trajectory)
    assert nodes["las2_node"]["offline_expected_frames"] == len(frozen.splitlines()) - 1
    assert trajectory.read_bytes() == frozen
    assert not (target / "map_from_visual_map.json").exists()

def test_resumed_launch_uses_recorded_crops(indexed_site, tmp_path, monkeypatch):
    """The recorded crop order must take priority over current live launch settings."""
    site = indexed_site
    record_poses(site)
    site.prepare_fusion()
    site.save_trajectory()
    layout = runpy.run_path(str(BRINGUP / "scripts/stereo_layout.py"))
    layout["apply_left_eye_side"](site.camera, "right")
    site.configure_replay(16)
    target = tmp_path / "rebuilt"
    nodes, callbacks = prepare_offline_launch(
        site, target, monkeypatch, trajectory_site=str(site.root), left_eye_side="left")
    assert not nodes
    (target / "visual/map.bin").write_bytes(b"fixture")
    callbacks[0]()
    las2 = nodes["las2_node"]
    mapping = nodes["mapping_node"]
    replay = nodes["session_replay_publisher"]
    assert (las2["left_crop_x"], las2["right_crop_x"]) == (2080, 160)
    assert las2["offline_expected_frames"] == 3
    assert replay["replay_ack_topic"] == mapping["offline_ack_topic"] == las2["offline_ack_topic"]
    assert replay["replay_pose_topic"] == mapping["pose_topic"]
    assert replay["replay_completion_topic"] == las2["offline_complete_topic"]
    assert replay["replay_display_ready_topic"] == las2["ready_topic"]
    assert not mapping["gravity_align_map"]
    assert mapping["surface_pcd_file"] == str(target / "planning/map.pcd")
