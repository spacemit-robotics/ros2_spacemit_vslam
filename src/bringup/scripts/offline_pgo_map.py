"""Build one navigation site from an embedded-IMU stereo recording on K3."""

import csv
import json
from pathlib import Path
import shutil

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml


# Both BuildLocalizationMap and the map.bin reader enforce this view limit.
MAX_LOCALIZATION_VIEWS = 1024

# Use the original offline navigation settings in the gravity-aligned map frame.
# Obstacles and unobserved cells stay blocked. The clearance penalty decays with distance.
PLANNER_OPTIONS = {
    "binary_traversability": True, "obstacle_cost": 50.0,
    "obstacle_inflation_radius_m": 1.0, "obstacle_inflation_cost": 30.0,
    "obstacle_inflation_decay_length_m": 0.22, "smooth_path": False,
    "cost_threshold": 30.0, "step_cost_weight": 0.25,
    "surface_adjacency": True, "max_step_height": 0.22, "clearance_enabled": False,
    "snap_radius": 0.6, "snap_height_tolerance": 0.3,
}


def _read(path):
    """Read one JSON artifact, propagating missing files and malformed data."""
    return json.loads(path.read_text(encoding="utf-8"))

def _write(path, value):
    """Publish a complete artifact without exposing a half-written navigation transform."""
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)

def _csv(path):
    """Read frame records without their coordinate-frame comment lines."""
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(line for line in stream if not line.startswith("#")))

def _selection(directory, frames):
    """Join indexed packets and poses by source index and exact exposure time."""
    path = directory / "targets.csv"
    with path.open("x", encoding="utf-8") as stream:
        stream.write("source_frame_index,image_timestamp_ns,selection\n")
        for index, stamp in frames:
            stream.write(f"{index},{stamp},valid\n")
    return path

def _poses(rows):
    """Return translation and rotation arrays for a finite set of rigid transforms."""
    if not rows:
        raise ValueError("Empty trajectory")
    values = np.array([
        [float(row[key]) for key in ("tx", "ty", "tz", "qx", "qy", "qz", "qw")]
        for row in rows
    ])
    if not np.isfinite(values).all() or not np.allclose(
            np.linalg.norm(values[:, 3:], axis=1), 1.0, atol=1e-5):
        raise ValueError("Invalid VSLAM pose in the recorded trajectory")
    return values[:, :3], Rotation.from_quat(values[:, 3:])

def _correct_trajectory(local, anchors):
    """Apply PGO corrections to measured poses, never interpolating across lost frames.

    Compute visual_map_from_local at retained keyframes. Interpolate this correction
    only, preserving the measured local camera motion between those keyframes.
    """
    times = np.array([int(row["image_timestamp_ns"]) for row in local], dtype=np.int64)
    key_times = np.array([int(row["timestamp_ns"]) for row in anchors], dtype=np.int64)
    positions = np.searchsorted(times, key_times)
    if (len(key_times) < 2 or np.any(np.diff(times) <= 0) or np.any(np.diff(key_times) <= 0)
            or np.any(positions >= len(times)) or not np.array_equal(times[positions], key_times)):
        raise ValueError("The saved visual map does not match the VIO exposure sequence")
    local_t, local_r = _poses(local)
    anchor_t, anchor_r = _poses(anchors)
    correction = anchor_r * local_r[positions].inv()
    offset = anchor_t - correction.apply(local_t[positions])
    relative = times - times[0]
    knots = relative[positions]
    rotation = Slerp(knots, correction)(np.clip(relative, knots[0], knots[-1]))
    translation = np.column_stack([np.interp(relative, knots, axis) for axis in offset.T])
    return times, rotation.apply(local_t) + translation, rotation * local_r

def _gravity_alignment(gravity):
    """Use the mapping node's projected X axis and upward Z convention."""
    length = np.linalg.norm(gravity)
    if not 8.0 < length < 12.0:
        raise ValueError("No valid fused gravity reference for navigation")
    up = -gravity / length
    x_axis = np.array([1., 0., 0.]) - up * up[0]
    if np.dot(x_axis, x_axis) < 1e-6:
        x_axis = np.array([0., 1., 0.]) - up * up[1]
    x_axis /= np.linalg.norm(x_axis)
    return Rotation.from_matrix(np.stack([x_axis, np.cross(up, x_axis), up]))

def _limit_localization_views(frames, anchors, indices):
    """Keep every VSLAM anchor and use spare views to cover the largest gaps."""
    if len(indices) <= MAX_LOCALIZATION_VIEWS:
        return indices
    selected = np.unique(anchors)
    if len(selected) > MAX_LOCALIZATION_VIEWS:
        raise ValueError(f"VSLAM keyframes exceed the {MAX_LOCALIZATION_VIEWS}-view map limit")
    candidates = np.setdiff1d(indices, selected)
    while len(selected) < MAX_LOCALIZATION_VIEWS:
        right = np.searchsorted(selected, candidates)
        before = selected[np.maximum(right - 1, 0)]
        after = selected[np.minimum(right, len(selected) - 1)]
        distance = np.minimum(
            np.abs(frames[candidates] - frames[before]),
            np.abs(frames[candidates] - frames[after])
        )
        farthest = candidates[distance == distance.max()]
        slots = MAX_LOCALIZATION_VIEWS - len(selected)
        if len(farthest) > slots:
            # Spread equal-priority views over the recording, including its tail.
            farthest = farthest[np.linspace(0, len(farthest) - 1, slots, dtype=np.int64)]
        selected = np.union1d(selected, farthest)
        candidates = np.setdiff1d(candidates, farthest, assume_unique=True)
    return selected.tolist()

class MappingSite:
    """Own a fresh site and the ordered transitions between hardware replay passes."""

    def __init__(
        self, video, directory, camera_file, calibration, imu_calibration, fps, trajectory_site=""
    ):
        """Create the site directories and copy the calibration used for replay.

        Args:
            video: Stereo recording used for all passes.
            directory: New or empty site directory.
            camera_file: Camera configuration in JSON format.
            calibration: Stereo calibration file.
            imu_calibration: IMU calibration, possibly the same file as calibration.
            fps: Replay rate in frames per second, or zero to infer it from timestamps.
            trajectory_site: Optional site providing the trajectory and calibration
                for the same recording.

        Raises:
            ValueError: If the inputs are invalid or the site contains prior outputs.
            OSError: If required files cannot be read or the site cannot be created.
        """
        self.video = Path(video).expanduser().resolve(strict=True)
        self.root = Path(directory).expanduser().resolve()
        self.source = self.root / "source"
        self.index = self.source / "index"
        self.visual = self.root / "visual"
        self.planning = self.root / "planning"
        self.calibration = self.root / "calibration.yaml"
        self.imu = self.calibration
        self.camera_file = self.root / "camera.json"
        self.fps = fps
        self.stats = {}
        if not self.video.is_file() or not directory or fps < 0:
            raise ValueError("Expected a stereo MP4, a new site directory and nonnegative FPS")
        if self.root.exists() and any(self.root.iterdir()):
            raise ValueError(f"Refusing to overwrite an existing site: {self.root}")
        self.previous = Path(trajectory_site).expanduser().resolve() if trajectory_site else None
        if self.previous:
            camera_file = self.previous / "camera.json"
            calibration = self.previous / "calibration.yaml"
            imu = self.previous / "imu_calibration.yaml"
            imu_calibration = imu if imu.is_file() else calibration
            self.manifest = _read(self.previous / "source/manifest.json")
            if not self.video.samefile(self.manifest["video"]):
                raise ValueError("The trajectory belongs to a different recording")
        self.camera = _read(Path(camera_file).expanduser())
        self.index.mkdir(parents=True)
        self.planning.mkdir()
        shutil.copyfile(Path(calibration).expanduser(), self.calibration)
        if not Path(imu_calibration).expanduser().samefile(Path(calibration).expanduser()):
            self.imu = self.root / "imu_calibration.yaml"
            shutil.copyfile(Path(imu_calibration).expanduser(), self.imu)
        self.camera["calibration"]["file"] = self.calibration.name

    def configure_replay(self, window):
        """Persist the selected stereo layout and retain every in-flight pair until fusion."""
        buffers = self.camera.setdefault("buffers", {})
        buffers["max_exported_pairs"] = max(window, buffers.get("max_exported_pairs", 0))
        _write(self.camera_file, self.camera)

    def save_trajectory(self):
        """Publish a checkpoint only if its keyframes can be matched on resume."""
        self._keyframe_anchors()
        _write(self.root / "trajectory.json", {
            "map_from_visual_map": self.transform.tolist(), "mapping": self.stats,
        })

    def reuse_trajectory(self):
        """Reuse optimized poses from a trajectory checkpoint or a completed site."""
        source = self.previous / "trajectory.json"
        if not source.is_file():
            source = self.previous / "map_from_visual_map.json"
        alignment = _read(source)
        self.transform = np.asarray(alignment["map_from_visual_map"], dtype=float)
        self.stats = alignment["mapping"]
        poses = _csv(self.previous / "trajectory.csv")
        _poses(poses)
        self.fusion = [
            (int(row["source_frame_index"]), int(row["image_timestamp_ns"]))
            for row in _csv(self.previous / "planning/targets.csv")
        ]
        if (len(self.fusion) != self.stats["fused"]
                or [int(row["timestamp_ns"]) for row in poses] != [t for _, t in self.fusion]):
            raise ValueError("The frozen trajectory does not match the selected exposures")
        self.visual.mkdir()
        for name in ("slam_poses.csv", "slam_save_summary.json"):
            shutil.copyfile(self.previous / "visual" / name, self.visual / name)
        shutil.copytree(self.previous / "source", self.source, dirs_exist_ok=True)
        shutil.copyfile(self.previous / "trajectory.csv", self.root / "trajectory.csv")
        self._write_fusion_manifest()

    def prepare_slam(self):
        """Select the covered IMU interval and derive the capture rate from the camera clock."""
        summary = _read(self.index / "replay_summary.json")
        if not summary["complete"] or not summary["indexed"]:
            raise ValueError("Camera failed to decode the original video")
        with (self.index / "timestamps.txt").open(encoding="utf-8") as stream:
            frames = [
                (int(row["frame_index"]), int(row["timestamp_ns"]))
                for row in csv.DictReader(stream, delimiter=" ")
            ]
        if (
            len(frames) != summary["camera_frames"] or len(frames) < 2
            or any(
                index != i or stamp <= 0 or (i and stamp <= frames[i - 1][1])
                for i, (index, stamp) in enumerate(frames)
            )
        ):
            raise ValueError("Incomplete video index")
        first, last = summary["first_imu_ns"], summary["last_imu_ns"]
        shift = summary["timeshift_cam_imu_ns"]
        self.targets = [(i, t) for i, t in frames if first <= t + shift <= last]
        if len(self.targets) < 2:
            raise ValueError("Embedded IMU does not cover the camera exposures")
        if not self.fps:
            self.fps = round(1e9 / np.median(np.diff([t for _, t in frames])))
        self.camera["camera"]["fps"] = self.fps
        _write(self.camera_file, self.camera)
        self.stats.update(
            video_frames=len(frames), imu_samples=summary["imu_samples"],
            imu_covered=len(self.targets), camera_fps=self.fps,
            uncovered_head=self.targets[0][0],
            uncovered_tail=len(frames) - 1 - self.targets[-1][0]
        )
        self.manifest = {
            "format_version": 1, "container": "mp4", "codec": "mjpeg",
            "timestamp_source": self.camera["timestamp"]["source"],
            "video": str(self.video), "timestamps": "index/timestamps.txt",
            "targets": _selection(self.source, self.targets).name,
        }
        _write(self.source / "manifest.json", self.manifest)

    def _check_replay(self, directory, count):
        """Require a complete camera stream and one consumer receipt per target."""
        result = _read(directory / "replay_summary.json")
        if (not result["complete"] or result["camera_frames"] != self.stats["video_frames"]
                or result["targets"] != count or result["acknowledged"] != count
                or (directory == self.planning and not result["completion_received"])):
            raise ValueError(f"Incomplete camera replay: {directory}")

    def prepare_fusion(self):
        """Freeze the map-frame trajectory used by the LAS2 and TSDF pass."""
        self._check_replay(self.source, len(self.targets))
        summary = _read(self.visual / "slam_save_summary.json")
        if (not summary["success"] or summary["world_epoch"] != 1
                or summary["mapping_failures"] or summary["mapping.dropped"]
                or summary["mapping.submitted"] != summary["mapping.integrated"]):
            raise ValueError(f"Cannot fuse an incomplete or disconnected visual map: {summary}")
        frames = _csv(self.source / "vio_frames.csv")
        mapped = _csv(self.source / "slam_live.csv")
        anchors = _csv(self.visual / "slam_poses.csv")

        def identity(row):
            return int(row["source_frame_index"]), int(row["image_timestamp_ns"])

        for name, rows in (("vio_frames", frames), ("slam_live", mapped)):
            writes = _read(self.source / f"{name}.csv.summary.json")
            if writes["write_failed"] or writes["dropped"] or writes["written"] != len(rows):
                raise ValueError(f"Incomplete recording of {name} poses")
        if not _read(self.source / "vio_dma_audit.json")["clean"]:
            raise ValueError("VIO did not release all camera buffers cleanly")
        if [identity(row) for row in frames] != self.targets:
            raise ValueError("VIO did not consume the indexed exposure sequence")
        valid = {
            identity(row): row for row in frames
            if row["status"] == "ok" and row["estimate_timestamp_ns"] == row["image_timestamp_ns"]
        }
        # A propagation-only prediction lacks a map update. Do not fuse its depth.
        self.fusion = [identity(row) for row in mapped]
        if any(key not in valid for key in self.fusion):
            raise ValueError("A mapped pose has no corresponding tracked exposure")
        local = [valid[key] for key in self.fusion]
        if (not local or len(anchors) != summary["pose_count"]
                or len(valid) != summary["tracked_frames"]):
            raise ValueError("Missing poses in saved SLAM snapshot")
        times, positions, rotations = _correct_trajectory(local, anchors)
        reference = np.flatnonzero(times == summary["gravity_timestamp_ns"])
        if len(reference) != 1:
            raise ValueError("Gravity reference has no corresponding mapped image")
        gravity = rotations[int(reference[0])].apply(summary["gravity_rig"])
        alignment = _gravity_alignment(gravity)
        self.transform = np.eye(4)
        self.transform[:3, :3] = alignment.as_matrix()
        path = np.column_stack((alignment.apply(positions), (alignment * rotations).as_quat()))
        with (self.root / "trajectory.csv").open("x", encoding="utf-8") as stream:
            stream.write("timestamp_ns,tx,ty,tz,qx,qy,qz,qw\n")
            for stamp, pose in zip(times, path):
                stream.write(f"{stamp}," + ",".join(format(v, ".17g") for v in pose) + "\n")
        self._write_fusion_manifest()
        self.stats.update(
            tracked=len(valid), keyframes=len(anchors), fused=len(local),
            verified_loops=summary["mapping.verified_loop_count"],
            optimizations=summary["mapping.optimization_count"],
            path_length_m=float(np.linalg.norm(np.diff(path[:, :3], axis=0), axis=1).sum()),
        )

    def _keyframe_anchors(self):
        """Match admitted keyframes to frozen exposures, including poses culled by PGO.

        Return the exposure timestamps, admission indices and retained timestamps.
        Raise ValueError if the history cannot reproduce the localization views.
        """
        summary = _read(self.visual / "slam_save_summary.json")
        retained = [int(row["timestamp_ns"]) for row in _csv(self.visual / "slam_poses.csv")]
        # A checkpoint without admission history can only be reused when no poses were culled.
        admitted = summary.get("keyframe_stamps_ns", retained)
        if (not isinstance(admitted, list) or not admitted
                or summary.get("mapping.submitted", len(admitted)) != len(admitted)):
            raise ValueError("Incomplete keyframe admission history in slam_save_summary.json")
        stamps = np.array([stamp for _, stamp in self.fusion], dtype=np.int64)
        anchors = np.searchsorted(stamps, admitted)
        if (len(retained) < 2 or np.any(np.diff(admitted) <= 0)
                or not np.isin(retained, admitted).all() or np.any(anchors >= len(stamps))
                or not np.array_equal(stamps[anchors], admitted)):
            raise ValueError("A localization keyframe is missing from the optimized trajectory")
        return stamps, anchors, retained

    def select_localization_poses(self):
        """Fill gaps at 24-frame intervals while the localization map has capacity."""
        stamps, anchors, retained = self._keyframe_anchors()
        frames = np.array([index for index, _ in self.fusion], dtype=np.int64)
        endpoints = np.unique(np.r_[0, anchors, len(stamps) - 1])
        selected = set(endpoints)
        max_gap = 24
        for first, last in zip(endpoints, endpoints[1:]):
            count = (frames[last] - frames[first] + max_gap - 1) // max_gap
            samples = np.linspace(frames[first], frames[last], count + 1, dtype=np.int64)
            selected.update(np.searchsorted(frames, samples))
        # The admission log includes culled poses, so it can outgrow map.bin on a long
        # recording. Keep all final graph anchors, then spread other views across the route.
        required = (anchors if len(anchors) <= MAX_LOCALIZATION_VIEWS
                    else np.searchsorted(stamps, retained))
        indices = _limit_localization_views(frames, required, sorted(selected))

        # Recover the visual frame for the database. The navigation bridge applies gravity once.
        xyz, rotations = _poses(_csv(self.root / "trajectory.csv"))
        inverse = Rotation.from_matrix(self.transform[:3, :3]).inv()
        positions = inverse.apply(xyz[indices] - self.transform[:3, 3])
        poses = np.column_stack((positions, (inverse * rotations[indices]).as_quat()))
        with (self.visual / "keyframes.csv").open("x", encoding="utf-8") as stream:
            stream.write("timestamp_ns,tx,ty,tz,qx,qy,qz,qw\n")
            for stamp, pose in zip(stamps[indices], poses):
                stream.write(f"{stamp}," + ",".join(format(v, ".17g") for v in pose) + "\n")
        self.stats.update(localization_candidates=len(indices), admitted_keyframes=len(anchors))

    def _write_fusion_manifest(self):
        """Pair each pose with its original image without re-encoding the video."""
        _write(self.planning / "manifest.json", {
            **self.manifest, "timestamps": "../source/index/timestamps.txt",
            "targets": _selection(self.planning, self.fusion).name,
        })

    def fusion_outputs_ready(self):
        """Wait for the atomically published PCD and the last byte of the LAS2 summary."""
        if not (self.planning / "map.pcd").is_file():
            return False
        try:
            _read(self.planning / "las2_summary.json")
        except (FileNotFoundError, json.JSONDecodeError):
            return False
        return True

    def check_fusion(self):
        """Require the complete LAS2 export queue and a nonempty TSDF surface."""
        self._check_replay(self.planning, len(self.fusion))
        result = _read(self.planning / "las2_summary.json")
        if (
            not result["complete"] or not result["complete_sent"] or result["outstanding"]
            or any(
                result[key] != len(self.fusion)
                for key in ("accepted", "dispatched", "published", "acknowledged")
            )
        ):
            raise ValueError("LAS2 did not complete all frozen poses")
        with (self.planning / "map.pcd").open("rb") as stream:
            for line in stream:
                if line.startswith(b"POINTS "):
                    self.stats["points"] = int(line.split()[1])
                    break
        if not self.stats.get("points"):
            raise ValueError("TSDF did not produce a usable surface")

    def slicing_base(self, requested):
        """Return the PCT slice origin in metres for a manual base or the observed start floor."""
        if requested != "auto":
            return float(requested)
        from pct_global_planner.generate_tomogram import TomographyConfig, read_pcd

        config = TomographyConfig()
        poses = np.loadtxt(
            self.root / "trajectory.csv", delimiter=",", skiprows=1,
            usecols=(1, 2, 3), max_rows=120, ndmin=2
        )
        start = np.median(poses, axis=0)
        points = read_pcd(self.planning / "map.pcd")
        delta = points - start
        near = np.linalg.norm(delta[:, :2], axis=1) <= 2.5
        below = points[near & (delta[:, 2] <= -0.12) & (delta[:, 2] >= -1.50)]
        # Count each XY cell once per height bin so a dense wall cannot dominate the floor.
        if len(below):
            xy = np.floor(below[:, :2] / config.resolution)
            bins = np.floor((below[:, 2] - (start[2] - 1.50)) / 0.025)
            support = np.unique(np.column_stack((bins, xy)).astype(np.int32), axis=0)
            counts = np.bincount(support[:, 0])
            peak = np.convolve(counts, np.ones(3, dtype=np.int64), mode="same").argmax()
            height = float(np.median(below[np.abs(bins - peak) <= 1, 2]))
        else:
            height = float(start[2] - 0.22)
        self.stats.update(floor_height_m=height, floor_estimated=bool(len(below)))
        # PCT adds one slice to its base. The first cut belongs 18 cm above the floor.
        return height + 0.18 - config.slice_height

    def finish(self):
        """Publish the site transform only after the planning map is readable."""
        # A trajectory-only run does not require the native PCT route planner.
        from pct_global_planner.tomogram import TomogramPlanner

        planner = TomogramPlanner(self.planning / "nav_map.npz", frame_id="map", **PLANNER_OPTIONS)
        if not planner.traversable.any():
            raise ValueError("The planning map contains no traversable cells")
        parameters = dict(PLANNER_OPTIONS, tomogram_frame="map", goal_use_map_height=True)
        with (self.planning / "pct.yaml").open("x", encoding="utf-8") as stream:
            yaml.safe_dump({"pct_global_planner": {"ros__parameters": parameters}}, stream)
        if not (self.visual / "map.bin").is_file():
            raise ValueError("Missing CosPlace + ALIKED map")
        self.stats.update(
            ground_cells=int(planner.valid_ground.sum()),
            traversable_cells=int(planner.traversable.sum()),
            layers=int(planner.n_layers)
        )
        # The existing navigation preview expects map coordinates, whereas the
        # saved SLAM snapshot must stay in its native visual coordinate system.
        display = self.root / "display"
        display.mkdir()
        anchors = _csv(self.visual / "keyframes.csv")
        alignment = Rotation.from_matrix(self.transform[:3, :3])
        xyz = alignment.apply(_poses(anchors)[0]) + self.transform[:3, 3]
        with (display / "map_keyframes.csv").open("x", encoding="utf-8") as stream:
            stream.write("keyframe_id,timestamp_ns,x,y,z\n")
            for index, (row, point) in enumerate(zip(anchors, xyz)):
                x, y, z = point
                stream.write(f"{index},{row['timestamp_ns']},{x:.9g},{y:.9g},{z:.9g}\n")
        _write(self.root / "map_from_visual_map.json", {
            "map_from_visual_map": self.transform.tolist(), "mapping": self.stats,
        })
