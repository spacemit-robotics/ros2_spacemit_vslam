/**
 * @file spacemit_vslam.h
 * @brief Track a calibrated stereo rig, persist maps and relocalize observations.
 * Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef SPACEMIT_VSLAM_H
#define SPACEMIT_VSLAM_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace spacemit_vslam::localization {

// Functional C++17 interface for Linux applications using a compatible compiler
// and C++ standard-library ABI. Backend objects and storage layouts are private.
#if defined(_WIN32)
#if defined(SPACEMIT_VSLAM_EXPORT)
#define SPACEMIT_VSLAM_PUBLIC __declspec(dllexport)
#else
#define SPACEMIT_VSLAM_PUBLIC __declspec(dllimport)
#endif
#else
#define SPACEMIT_VSLAM_PUBLIC __attribute__((visibility("default")))
#endif

// Metres and unit quaternion (x,y,z,w). Camera axes: x right, y down, z forward.
// A transform named destination_from_source maps source coordinates to destination.
struct Pose {
    std::array<float, 3> translation_m{};
    std::array<float, 4> orientation_xyzw{0, 0, 0, 1};
};

/// Image dimensions in pixels.
struct ImageExtent {
    std::int32_t width_px = 0, height_px = 0;
};

/// Pinhole intrinsics at the specified image resolution.
struct CameraIntrinsics {
    ImageExtent image;
    std::array<float, 2> focal_length_px{}, principal_point_px{};
};

/// Lens model and its ordered calibration coefficients.
struct LensDistortion {
    enum class Model {
        kPinhole,
        kEquidistant,
        kRadtan,
        kRational,
        // Compatibility names retain the same numeric values.
        Pinhole = kPinhole,
        Equidistant = kEquidistant,
        Radtan = kRadtan,
        Rational = kRational,
    };
    Model model = Model::kPinhole;
    // kPinhole takes no coefficients. kEquidistant takes k1,k2,k3,k4.
    // kRadtan takes k1,k2,p1,p2 and an optional k3.
    // kRational: k1,k2,p1,p2,k3,k4,k5,k6. Coefficients are dimensionless.
    std::vector<float> coefficients;
};

/// Intrinsics and camera-to-rig transform for one sensor.
struct CameraCalibration {
    // Resize only the image extent, focal length and principal point.
    CameraIntrinsics intrinsics;
    LensDistortion distortion;
    Pose body_from_camera;
};

/// Continuous-time noise parameters in the units documented by InertialCalibration.
struct SensorNoise {
    float white_noise_density = 0;
    float bias_random_walk = 0;
};

/// Sampling rate, noise model and sensor-to-rig transform.
struct InertialCalibration {
    float sample_rate_hz = 0;
    // Angular: rad/s/sqrt(Hz), rad/s^2/sqrt(Hz).
    SensorNoise angular_noise;
    // Linear: m/s^2/sqrt(Hz), m/s^3/sqrt(Hz).
    SensorNoise linear_noise;
    Pose body_from_sensor;
};

/// Left and right cameras in order, with an optional calibrated IMU.
struct RigCalibration {
    std::vector<CameraCalibration> cameras;
    std::vector<InertialCalibration> inertial_sensors;
};

// Borrowed read-only host pixels for Process, CaptureObservation or SubmitIntermediateImage.
// Rows may be padded. A nonzero pitch is in bytes per row. DMA-BUF ownership stays outside.
// Set pitch to zero for packed rows.
struct InputImage {
    enum class PixelFormat : std::uint8_t {
        kMono8 = 0,
        kRgb8 = 1,
        // Compatibility names retain the same numeric values.
        Mono8 = kMono8,
        Rgb8 = kRgb8,
    };
    PixelFormat format = PixelFormat::kMono8;
    const void* pixels = nullptr;
    std::int32_t width = 0, height = 0, pitch = 0;
    std::int64_t timestamp_ns = 0;
    std::uint32_t camera_index = 0;
};

/// Rectified stereo geometry shared with external depth producers.
struct StereoProjection {
    CameraIntrinsics left;
    double baseline_m = 0;
    // Row-major rotation from raw left optical coordinates to rectified left.
    std::array<double, 9> rectified_from_left{};
};

// Borrowed, packed FP32 horizontal disparity (pixels at disparity resolution).
// Generated from this session's rectified pair, with identical crop and field of view.
struct ReadyStereoDisparity {
    const float* pixels = nullptr;
    std::size_t pixel_count = 0;
    ImageExtent extent;
    std::int64_t left_timestamp_ns = -1, right_timestamp_ns = -1;
};

/**
 * @brief Convert a depth image to rectified horizontal disparity on the caller thread.
 * @param depth Non-null buffer of axial depths in metres. Invalid depths are skipped.
 * @param float_count Accessible float elements, including padding between rows.
 * @param stride_floats Row stride in floats, at least the source image width.
 * @param source Depth camera intrinsics at the input resolution.
 * @param left_from_depth Transform from the depth sensor to the raw left camera.
 * @param target Stereo calibration returned by Session::GetStereoProjection().
 * @return Packed disparity in pixels at source resolution, zero where no surface projects.
 * @throws std::invalid_argument for invalid calibration, buffer or stride.
 */
SPACEMIT_VSLAM_PUBLIC std::vector<float> ProjectDepthDisparity(const float* depth,
    std::size_t float_count, std::size_t stride_floats, const CameraIntrinsics& source,
    const Pose& left_from_depth, const StereoProjection& target);
// ABI compatibility for applications built against the original SDK API.
// Parameters, return values and exceptions match ProjectDepthDisparity().
SPACEMIT_VSLAM_PUBLIC std::vector<float> project_depth_disparity(const float* depth,
    std::size_t float_count, std::size_t stride_floats, const CameraIntrinsics& source,
    const Pose& left_from_depth, const StereoProjection& target);

/// Calibrated IMU sample on the same clock as the images.
struct InertialSample {
    std::int64_t timestamp_ns = 0;
    // Calibrated inertial-sensor axes, before estimated bias correction.
    std::array<float, 3> acceleration_m_s2{}, angular_velocity_rad_s{};
};

struct PoseCovariance {
    // Row-major 6x6 covariance ordered x,y,z,roll,pitch,yaw. Translation is in
    // metres and fixed XYZ roll/pitch/yaw angles in radians. These are the
    // backend's existing pose-parameter coordinates, not a Lie-tangent covariance.
    std::array<float, 36> matrix{};
};

/// Pose at the image timestamp, absent when local tracking is unavailable.
struct PoseEstimate {
    std::int64_t timestamp_ns = 0;
    std::optional<Pose> tracking_from_body;
    // Unavailable uncertainty is absent; it is never represented by a zero matrix.
    std::optional<PoseCovariance> uncertainty;
};

/// Track identifier and observed pixel coordinates in the named sensor.
struct FeatureObservation {
    std::uint64_t track_id = 0;
    std::uint32_t sensor_id = 0;
    std::array<float, 2> pixel{};
};

struct InertialBias {
    // Calibrated inertial-sensor axes.
    std::array<float, 3> angular_rad_s{}, linear_m_s2{};
};

struct InertialState {
    // Velocity of the inertial sensor origin, expressed in tracking axes.
    std::array<float, 3> velocity_tracking_m_s{};
    InertialBias estimated_bias;
};

/// Named scalar diagnostic. Ignore unknown names.
struct Metric {
    std::string name;
    double value = 0;
};

// Optional functional metrics: tracking.feature_count, tracking.pose_input_count,
// tracking.reprojection_rmse_px, tracking.predicted_pose, tracking.processing_ms.
// Missing names are unavailable; ignore unknown names. pose_inputs are candidate
// observations, not guaranteed accepted inliers. Solver internals stay private.
// Successful solves for this frame report tracking.estimator.optimization_ms and
// tracking.estimator.marginalization_ms (zero if skipped), with 0/1 indicators
// tracking.estimator.full_window and tracking.estimator.initialized_now.
// Solver outcome is reported as tracking.estimator.converged (0/1) and
// tracking.estimator.accepted_steps (count).
// These timings exclude the background initialization solve.
struct FrameQuality {
    bool available = false;
    std::vector<Metric> metrics;
    std::vector<FeatureObservation> pose_inputs;
};

/// Owned result for one processed stereo pair, including optional map and IMU data.
struct TrackingResult {
    PoseEstimate image_pose;
    std::optional<Pose> map_pose;
    // True for a current visual-inertial correction. During brief PnP loss
    // image_pose, imu and gravity can instead carry an open-loop prediction;
    // GetStatus().local_tracking then reports kInertialOnly.
    bool imu_fusion_active = false;
    // True when the online estimator rejected this frame's update but the
    // frontend still produced a visual-only pose. image_pose carries that VO
    // pose (no imu/gravity) while the estimator recovers.
    bool visual_only_fallback = false;
    std::optional<InertialState> imu;
    std::optional<std::array<float, 3>> gravity;
    FrameQuality diagnostics;
    std::string map_error;
    double map_submit_ms = 0;
};

/// Source of the latest local estimate. Assess navigation confidence separately.
enum class LocalTrackingStatus : std::uint8_t {
    kNoObservation,
    kUnavailable,
    kVisualOnly,
    kVisualInertial,
    // Open-loop prediction from the latest visual-inertial estimate (up to one second).
    kInertialOnly,
    // Compatibility names retain the same numeric values.
    NoObservation = kNoObservation,
    Unavailable = kUnavailable,
    VisualOnly = kVisualOnly,
    VisualInertial = kVisualInertial,
    InertialOnly = kInertialOnly,
};

/// Reason for degraded tracking on the latest accepted observation.
enum class LocalTrackingReason : std::uint8_t {
    kAwaitingObservation,
    kNone,
    kMissingInertialCoverage,
    kVisualTrackingFailed,
    kInertialEstimationFailed,
    kProcessingFailed,
    kTrackingTimeout,
    // Compatibility names retain the same numeric values.
    AwaitingObservation = kAwaitingObservation,
    None = kNone,
    MissingInertialCoverage = kMissingInertialCoverage,
    VisualTrackingFailed = kVisualTrackingFailed,
    InertialEstimationFailed = kInertialEstimationFailed,
    ProcessingFailed = kProcessingFailed,
    TrackingTimeout = kTrackingTimeout,
};

/// Snapshot returned by Session::GetStatus() on the caller sequence.
/// Timestamps use the calibrated input clock. Zero is valid and nullopt means no observation.
/// Check freshness, motion and solver quality independently, even when no new input arrives.
struct SessionStatus {
    // Nonzero, unique within this loaded library in this process. Pair with an
    // application run identity for cross-process use; moves preserve this ID.
    std::uint64_t session_id = 0;
    // Increments only after a successful reset; timestamps are cleared then.
    std::uint64_t local_reset_id = 0;
    LocalTrackingStatus local_tracking = LocalTrackingStatus::kNoObservation;
    LocalTrackingReason local_reason = LocalTrackingReason::kAwaitingObservation;
    std::optional<std::int64_t> latest_image_timestamp_ns;
    std::optional<std::int64_t> last_visual_pose_timestamp_ns;
    std::optional<std::int64_t> last_fused_pose_timestamp_ns;
    // Most recently submitted real sample, not an interpolated integration end.
    // May lie after the image time. This alone does not certify IMU coverage.
    std::optional<std::int64_t> last_imu_sample_timestamp_ns;
    // The caller validates asynchronous localization proposals before publishing
    // map_from_odom. The SDK does not assert that consumer-level validity.
    bool global_reference_valid = false;
    // Increments each time a new metric world frame is established (first
    // initialization or a post-loss re-initialization). Poses from different
    // epochs are not comparable and require map localization to bridge.
    std::uint32_t world_epoch = 0;
    // Initialization has collected a window but the dynamic solve was not
    // attempted yet: it waits for the translation excitation below.
    double excitation_translation_m = 0;
    double excitation_rotation_rad = 0;
};

/// Double-precision destination_from_source transform in metres with a unit quaternion (x,y,z,w).
struct RobotPose {
    std::array<double, 3> translation_m{};
    std::array<double, 4> orientation_xyzw{0, 0, 0, 1};
};

/// Installation transform used by Session::ConfigureRobotFrame().
struct RobotFrameConfig {
    // Maps base_link (X forward, Y left, Z up) into RigCalibration's body.
    // Includes the base origin, not just an optical-axis rotation. Supply the
    // measured installation explicitly; identity means rig and base coincide.
    RobotPose rig_from_base;
};

/// Availability of the base pose. Check convergence and navigation confidence separately.
enum class RobotFrameAvailability : std::uint8_t {
    kNotConfigured,
    kAwaitingInertialAlignment,
    kUnavailable,
    kInvalidAlignment,
    kAvailable,
    // Compatibility names retain the same numeric values.
    NotConfigured = kNotConfigured,
    AwaitingInertialAlignment = kAwaitingInertialAlignment,
    Unavailable = kUnavailable,
    InvalidAlignment = kInvalidAlignment,
    Available = kAvailable,
};

/// Snapshot returned by Session::GetRobotState() on the caller sequence.
/// The fixed odom frame aligns its up axis with gravity and its forward axis with the initial
/// base heading projected onto the horizontal plane. Pitch, roll and height remain observable.
/// Consumers must check age, motion and solver quality independently.
struct RobotState {
    std::uint64_t session_id = 0;
    std::uint64_t local_reset_id = 0;
    RobotFrameAvailability availability = RobotFrameAvailability::kNotConfigured;
    std::optional<std::int64_t> latest_image_timestamp_ns;
    std::optional<std::int64_t> last_fused_pose_timestamp_ns;
    // Current accepted fused image only. Empty after failure or reset; it is
    // never an IMU-only extrapolation, cached old pose or globally corrected pose.
    std::optional<RobotPose> odom_from_base;
    // Fixed reference within this local reset. It may survive a missing current
    // pose, but must never survive reset. It is not a published-map correction.
    std::optional<RobotPose> odom_from_tracking;
};

/// Pose and source timestamp in nanoseconds.
struct TimedPose {
    std::int64_t timestamp_ns = 0;
    Pose pose;
};

/// Snapshot of counters for the latest mapped trajectory.
struct MapStatistics {
    std::int64_t timestamp_ns = 0;
    std::vector<Metric> metrics;
};

/// Identifier of an accepted map task within a session.
using TaskId = std::uint64_t;
/// Completion status for a map operation.
enum class OperationStatus : std::uint8_t {
    kSucceeded,
    kNotFound,
    kUnsupported,
    kStaleObservation,
    kFailed,
    // Compatibility names retain the same numeric values.
    Succeeded = kSucceeded,
    NotFound = kNotFound,
    Unsupported = kUnsupported,
    StaleObservation = kStaleObservation,
    Failed = kFailed,
};

/// Path and optional revision identifying a saved visual map.
struct MapSource {
    // Backend-owned map directory. Maps are portable only between compatible backends.
    std::string location;
    // Optional exact map revision. The save result supplies it.
    std::string revision;
};

/// Expected body pose in the saved map frame.
struct PosePrior {
    Pose map_from_body;
};

struct SearchRegion {
    // Axis-aligned box in map coordinates, centered on prior.map_from_body.
    // The returned body position must lie inside all three positive half extents.
    std::array<float, 3> half_extent_m{0.5F, 0.5F, 0.5F};
};

// Immutable owned pixels plus the producing session's tracking reference.
// Copies share storage; snapshots can outlive the source image and be passed
// between threads. Submission still follows Session's caller-sequence rule.
class SPACEMIT_VSLAM_PUBLIC ObservationSnapshot {
public:
    ObservationSnapshot() noexcept;
    ~ObservationSnapshot();
    ObservationSnapshot(const ObservationSnapshot&) noexcept;
    ObservationSnapshot& operator=(const ObservationSnapshot&) noexcept;
    ObservationSnapshot(ObservationSnapshot&&) noexcept;
    ObservationSnapshot& operator=(ObservationSnapshot&&) noexcept;
    /// Return true for a default-constructed or moved-from snapshot.
    bool IsEmpty() const noexcept;
    /// Return the source timestamp in nanoseconds, or zero if IsEmpty().
    std::int64_t GetTimestampNs() const noexcept;

    // ABI compatibility. These are aliases of IsEmpty() and GetTimestampNs().
    bool empty() const noexcept;
    std::int64_t timestamp_ns() const noexcept;

private:
    struct Impl;
    explicit ObservationSnapshot(std::shared_ptr<const Impl> impl) noexcept;
    std::shared_ptr<const Impl> impl_;
    friend class Session;
};

// One caller-supplied local feature: pixel in the rectified left image plus its
// descriptor. The library does not compute learned descriptors itself.
struct LocalFeature {
    std::array<float, 2> pixel{};
    std::vector<float> descriptor;
};

/// Injected descriptors and their map-compatible profile.
struct LocalFeatureSet {
    // Must equal the saved map's descriptor_profile; a mismatch is rejected.
    std::string profile;
    std::vector<LocalFeature> features;
};

/// Data needed for a single map search.
struct RelocalizationRequest {
    MapSource map;
    ObservationSnapshot observation;
    // With no prior the saved map is searched using its stored visual descriptors.
    std::optional<PosePrior> prior;
    SearchRegion search;
    // Optional ALIKED features in the rectified left image. Empty requests SDK extraction.
    LocalFeatureSet features;
};

/// Asynchronous search result. Check status before using either pose.
struct LocalizationOutcome {
    TaskId task = 0;
    OperationStatus status = OperationStatus::kFailed;
    std::int64_t source_timestamp_ns = 0;
    // Compare with the current session and reset before consuming this result.
    std::uint64_t session_id = 0;
    std::uint64_t local_reset_id = 0;
    std::optional<Pose> map_from_body;
    // Present when the observation belongs to a retained tracking reference.
    std::optional<Pose> map_from_tracking;
    std::string error;
};

/// Destination directory for a new saved map.
struct MapExportRequest {
    std::string destination;
};

/// Asynchronous export result. The map is usable only after success.
struct SaveOutcome {
    TaskId task = 0;
    OperationStatus status = OperationStatus::kFailed;
    MapSource map;
    // Owned optimized trajectory captured before invoking completion.
    std::vector<TimedPose> trajectory;
    std::string error;
};

/// Map admission, storage, descriptor and telemetry settings.
struct MapOptions {
    bool enabled = false;
    // The default backend waits for each admitted keyframe even when background
    // processing is allowed. False also drains outstanding work on filtered frames.
    bool asynchronous = true;
    bool planar_motion = false;
    std::string cache_directory;
    std::uint32_t observation_retention_ms = 5000;
    std::uint32_t pending_update_limit = 0;
    std::uint32_t trajectory_limit = 0;
    // ALIKED inference manifest. Saving localization views also requires a CosPlace model.
    std::string learned_feature_manifest;
    // Retained keyframes double as relocalization views, so density sets recall. The
    // library caps this at its own limit.
    std::uint32_t retained_keyframes = 0;
    // Snapshot sessions create a new run_* under this root on each reset. A trajectory-only
    // session writes the native pose graph directly here and requires a fresh directory.
    std::string telemetry_directory;
    // Retained for source and binary compatibility. Loop verification is always geometric.
    bool loop_verify_learned = false;
};

/// Sensor combinations. This backend accepts kStereo and kStereoInertial.
enum class InputMode : std::uint8_t {
    kStereo = 0,
    kStereoInertial = 1,
    kMonocular = 2,
    // Compatibility names retain the same numeric values.
    Stereo = kStereo,
    StereoInertial = kStereoInertial,
    Monocular = kMonocular,
};

// Optional CosPlace place retrieval. When top_k > 0 the mapping run stores one global
// embedding per retained view and relocalization scans only the top_k closest views
// before the local descriptor verification. Requires a build with SPACEMIT_VSLAM_WITH_COSPLACE.
struct PlaceOptions {
    std::string config;
    std::string model;
    std::uint32_t top_k = 0;

    /// Return true when top_k is positive and both configuration paths are set.
    SPACEMIT_VSLAM_PUBLIC bool IsEnabled() const;

    // Source compatibility with the original inline spelling of IsEnabled().
    SPACEMIT_VSLAM_PUBLIC bool enabled() const;
};

/// Session settings. The default processes a stereo pair without IMU fusion.
struct Options {
    InputMode input_mode = InputMode::kStereo;
    bool export_features = false;
    bool export_pose_inputs = false;
    bool export_quality = false;
    // Allow background processing; this is not a cross-backend determinism guarantee.
    bool asynchronous_processing = true;
    // Line detection feeds the point-line frontend only. The backend line factors are
    // retired, so the detected lines have no consumer today and the default keeps them
    // off; enable explicitly when a downstream stage starts consuming lines again.
    bool enable_line_detection = false;
    // Alternate full-window and current-state VIO updates on scheduled keyframes.
    bool keyframe_scheduling = true;
    // Submit scheduled keyframes asynchronously; only effective with
    // asynchronous_processing, and overridable through VIO_ASYNC_KEYFRAMES.
    bool asynchronous_keyframes = true;
    // Extract ALIKED on the rectified left image when the caller supplies no features.
    bool extract_query_features = true;
    bool rectified_input = false;
    bool allow_stationary_initialization = false;
    double minimum_depth_m = 0;
    int verbosity = 0;
    MapOptions mapping;
    PlaceOptions place;
};

/// Bit positions returned by Session::GetCapabilities().
enum class Capability : std::uint64_t {
    kStereo = 1ULL << 0,
    kInertial = 1ULL << 1,
    kMapping = 1ULL << 2,
    kMapPersistence = 1ULL << 3,
    kRelocalization = 1ULL << 4,
    kFeatures = 1ULL << 5,
    kQuality = 1ULL << 6,
    kPoseInputs = 1ULL << 7,
    kMonocular = 1ULL << 8,
    // Compatibility names retain the same numeric values.
    Stereo = kStereo,
    Inertial = kInertial,
    Mapping = kMapping,
    MapPersistence = kMapPersistence,
    Relocalization = kRelocalization,
    Features = kFeatures,
    Quality = kQuality,
    PoseInputs = kPoseInputs,
    Monocular = kMonocular,
};

/// Choose a pose-only first pass when a separate process builds the localization database.
enum class MapOutput : std::uint8_t { kSnapshot, kTrajectoryOnly };

// Serialize inputs, mutation and queries on one caller sequence. Inputs share
// one monotonic clock; no shift is added here. Stereo image times differ <1 ms.
// Map callbacks can run inline or on an internal worker and must not reenter,
// destroy or move this Session. Callback exceptions are contained by the library.
// At most one map task is outstanding. Invalid/rejected submissions throw before
// acceptance; accepted tasks call completion exactly once, including failures.
// Destruction waits for tasks and callbacks while their closures remain alive.
class SPACEMIT_VSLAM_PUBLIC Session {
public:
    /**
     * @brief Create a session with a fresh local tracking reference.
     * @param rig Two calibrated cameras and, for inertial mode, a calibrated IMU.
     * @param options Tracking, mapping and retrieval settings, copied on construction.
     * @throws std::invalid_argument for invalid calibration or unsupported options.
     */
    Session(const RigCalibration& rig, const Options& options = {});  // NOLINT(runtime/explicit)
    /// As above, with explicit control over descriptor retention in the mapping backend.
    Session(const RigCalibration& rig, const Options& options, MapOutput output);
    ~Session();
    Session(Session&&) noexcept;
    Session& operator=(Session&&) noexcept;
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    /// Return the bitwise union of the capabilities supported by this library.
    static std::uint64_t GetCapabilities() noexcept;

    /// Discard the previous tracking reference and samples. Retain the robot extrinsics.
    void Reset();

    /// Return the latest status without checking freshness or navigation validity.
    SessionStatus GetStatus() const;

    /**
     * @brief Enable gravity-aligned base poses without changing the raw tracking output.
     * @param config Measured rig_from_base transform from base_link into the calibrated rig.
     * @throws std::logic_error outside inertial mode or after accepting an image in this reset.
     */
    void ConfigureRobotFrame(const RobotFrameConfig& config);

    /// Return the current fused base pose and fixed local reference, when available.
    RobotState GetRobotState() const;

    /**
     * @brief Buffer a calibrated sample for the next stereo-inertial update.
     * @param sample Finite IMU readings with a strictly increasing nonnegative timestamp.
     * @throws std::invalid_argument for invalid data, std::logic_error outside inertial mode
     *     or std::runtime_error if the sample buffer is full.
     */
    void SubmitImu(const InertialSample& sample);

    /**
     * @brief Track an intermediate left exposure without publishing a pose.
     * @param image New left image on the stereo clock, borrowed for this call.
     * @return True if accepted. Only an accepted image advances the left input clock.
     * @throws std::invalid_argument for invalid pixels, index or timestamp.
     */
    bool SubmitIntermediateImage(const InputImage& image);

    /**
     * @brief Copy one disparity plane for the next matching stereo pair.
     * @param disparity Packed LAS2 output. Null pixels clear the slot. Stale data is ignored.
     * @throws std::invalid_argument for invalid timestamps or buffer dimensions.
     */
    void SubmitDisparity(const ReadyStereoDisparity& disparity);

    /// Return the rectified left intrinsics, baseline and raw-to-rectified rotation.
    StereoProjection GetStereoProjection() const;

    /**
     * @brief Track a synchronized stereo pair using any matching buffered disparity.
     * @param images Borrowed images for cameras 0 and 1, with increasing timestamps.
     * @param masks Reserved for future use. Pass an empty vector.
     * @return Tracking result with an optional pose. Check GetStatus() after each call.
     * @throws std::invalid_argument for nonempty masks or invalid input.
     */
    TrackingResult Process(
        const std::vector<InputImage>& images, const std::vector<InputImage>& masks = {});

    /**
     * @brief Track a pair with a supplied disparity plane under the same input contract.
     * @param images Synchronized stereo pair, borrowed for the duration of this call.
     * @param masks Reserved. Must be empty.
     * @param disparity Borrowed packed pixels. Missing or mismatched planes are ignored.
     * @return Tracking result with an optional pose.
     * @throws std::invalid_argument for invalid input or a malformed matching plane.
     */
    TrackingResult Process(const std::vector<InputImage>& images,
        const std::vector<InputImage>& masks, const ReadyStereoDisparity& disparity);

    /// Copy the latest exported observations. Only camera 0 has data. Invalid indices throw.
    std::vector<FeatureObservation> GetFeatures(std::uint32_t camera) const;

    /// Copy candidate pose inputs when enabled. The same index rules apply as for GetFeatures().
    std::vector<FeatureObservation> GetPoseInputs(std::uint32_t camera) const;

    /// Return up to maximum_poses mapped poses. Zero applies only the configured trajectory limit.
    std::vector<TimedPose> GetTrajectory(std::uint32_t maximum_poses = 0) const;

    /// Drain mapping and return optimized rig poses. With telemetry this includes the
    /// native export refinement. An in-memory session returns the optimized snapshot.
    /// No further frames may be submitted until Reset(). Throws if mapping is disabled.
    std::vector<TimedPose> FinalizeTrajectory();

    /**
     * @brief Finish the native graph and optionally retrieve all admitted exposures.
     * @param admitted_stamps_ns Optional output for timestamps before keyframe culling.
     *        A non-null output requires mapping.telemetry_directory.
     * @return Retained poses after export refinement, in the SDK rig frame.
     * @throws std::runtime_error if the exported graph or its history is incomplete.
     * Call on the tracking sequence after the last Process() call.
     */
    std::vector<TimedPose> FinalizeTrajectory(std::vector<std::int64_t>* admitted_stamps_ns);

    /**
     * @brief Build a CosPlace + ALIKED map from frozen map-from-rig poses without tracking.
     * @param request Destination for a new map. Existing directories are rejected.
     * @param poses Strictly increasing keyframe exposures in visual map coordinates.
     * @param load_images Return the matching raw stereo pair, valid until the next call.
     * @return Number of views with usable 3D landmarks. Runs on the caller sequence.
     * @throws std::exception on missing models, invalid input or a failed export.
     */
    std::size_t BuildLocalizationMap(const MapExportRequest& request,
        const std::vector<TimedPose>& poses,
        const std::function<std::vector<InputImage>(std::int64_t)>& load_images);

    /// Return loop poses. The current backend exports only counts and returns an empty vector.
    std::vector<TimedPose> GetLoopClosures() const;

    /// Return mapping counters and timestamp, or default statistics if mapping is disabled.
    MapStatistics GetMapStats() const;

    /// Copy a calibrated stereo pair and its current tracking reference for Relocalize().
    ObservationSnapshot CaptureObservation(const std::vector<InputImage>& images) const;

    /**
     * @brief Search a saved map for a captured observation from this session.
     * @param request Source map, snapshot, search region and optional prior and descriptors.
     * @param completion Required callback receiving the pose or an error status.
     * @return Accepted task ID. Invalid requests and busy sessions throw before acceptance.
     */
    TaskId Relocalize(
        const RelocalizationRequest& request, std::function<void(LocalizationOutcome)> completion);

    /**
     * @brief Export a snapshot of a mapping session to a new directory.
     * @param request Nonempty destination path. Existing maps are never overwritten.
     * @param completion Required callback receiving the saved revision or an error status.
     * @return Accepted task ID. Invalid requests and busy sessions throw before acceptance.
     */
    TaskId SaveMap(const MapExportRequest& request, std::function<void(SaveOutcome)> completion);

    // ABI compatibility for older SDK clients. These aliases preserve the argument,
    // return, exception and threading contracts of the corresponding methods above.
    static std::uint64_t capabilities() noexcept;
    void reset();
    void submit_imu(const InertialSample& sample);
    bool submit_intermediate_image(const InputImage& image);
    void submit_disparity(const ReadyStereoDisparity& disparity);
    StereoProjection stereo_projection() const;
    TrackingResult process(
        const std::vector<InputImage>& images, const std::vector<InputImage>& masks = {});
    TrackingResult process(const std::vector<InputImage>& images,
        const std::vector<InputImage>& masks, const ReadyStereoDisparity& disparity);
    std::vector<FeatureObservation> features(std::uint32_t camera) const;
    std::vector<FeatureObservation> pose_inputs(std::uint32_t camera) const;
    std::vector<TimedPose> trajectory(std::uint32_t maximum_poses = 0) const;
    std::vector<TimedPose> loop_closures() const;
    MapStatistics map_stats() const;
    ObservationSnapshot capture_observation(const std::vector<InputImage>& images) const;
    TaskId relocalize(
        const RelocalizationRequest& request, std::function<void(LocalizationOutcome)> completion);
    TaskId save_map(const MapExportRequest& request, std::function<void(SaveOutcome)> completion);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace spacemit_vslam::localization
#endif  // SPACEMIT_VSLAM_H
