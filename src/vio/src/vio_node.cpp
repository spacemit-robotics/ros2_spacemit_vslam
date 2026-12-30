/**
 * @file vio_node.cpp
 * @brief Adapt synchronized camera and IMU descriptors to the native VSLAM SDK.
 */
#include <spacemit_vslam.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <rmw/qos_profiles.h>
#include <sys/sys_api.h>
#include <sys/vb_api.h>
#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <fstream>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <iomanip>
#include <limits>
#include <map>
#include <string_view>
#include <condition_variable>
#include <cerrno>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <functional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <memory>
#include "vio/rotation_bridge_queue.h"
#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <set>
#include <sstream>
#include <shared_mutex>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <common/msg/feature_point_array.hpp>
#include <common/msg/aliked_query.hpp>
#include <vio/executor_event.h>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <spacemit_camera/imu_frequency.h>
#include <spacemit_camera/kalibr_time_alignment.h>
#include "vio/frame_feature_diagnostics.h"
#include "vio/dma_import_audit.h"
#include "vio/frame_recorder.h"
#include "vio/imported_buffer.h"
#include "vio/imu_propagator.h"
#include "vio/localization_history.h"
#include "vio/localization_request.h"
#include "vio/observation_settings.h"
#include "vio/replay_manifest.h"
#include "vio/rig_calibration.h"
#include "vio/tracking_mode.h"

namespace vio
{
namespace localization = spacemit_vslam::localization;

using Frame = mpp_msgs::msg::MppVideoFrameDesc;
using StereoSyncPolicy = message_filters::sync_policies::ExactTime<Frame, Frame>;

// External ALIKED query packets have a fixed wire contract (common/msg/AlikedQuery):
// 128 descriptor values per feature, at most 1000 pixels_xy entries.
constexpr std::size_t kAlikedDescriptorValues = 128;
constexpr std::size_t kAlikedQueryMinFeatures = 20;
constexpr std::size_t kAlikedQueryMaxFeatures = 500;
constexpr std::int64_t kAlikedQueryWaitMs = 200;
constexpr double kAlikedQueryCacheSeconds = 3.0;
constexpr std::size_t kAlikedQueryCacheSize = 8;

// Session status reasons are the only structured signal for an invalid pose;
// keep the label stable so field logs can be grepped by reason.
const char* LocalReasonLabel(localization::LocalTrackingReason reason)
{
    switch (reason)
    {
    case localization::LocalTrackingReason::kAwaitingObservation:
        return "awaiting_observation";
    case localization::LocalTrackingReason::kNone:
        return "none";
    case localization::LocalTrackingReason::kMissingInertialCoverage:
        return "missing_inertial_coverage";
    case localization::LocalTrackingReason::kVisualTrackingFailed:
        return "visual_tracking_failed";
    case localization::LocalTrackingReason::kInertialEstimationFailed:
        return "inertial_estimation_failed";
    case localization::LocalTrackingReason::kProcessingFailed:
        return "processing_failed";
    case localization::LocalTrackingReason::kTrackingTimeout:
        return "tracking_timeout";
    }
    return "unknown";
}

struct DmaAuditFileCloser
{
    void operator()(std::FILE* file) const noexcept
    {
        if (file)
            (void)std::fclose(file);
    }
};

struct PendingStereo
{
    PendingStereo(Frame::ConstSharedPtr l, Frame::ConstSharedPtr r,
        const std::shared_ptr<DmaImportAudit>& audit, const rclcpp::Logger& logger)
        : left(std::move(l)), right(std::move(r)), left_buffer(left->token, audit, logger),
            right_buffer(right->token, audit, logger)
    {
    }

    Frame::ConstSharedPtr left;
    Frame::ConstSharedPtr right;
    ImportedBuffer left_buffer;
    ImportedBuffer right_buffer;
};

Eigen::Quaternionf QuaternionFromPose(const localization::Pose& pose)
{
    return Eigen::Quaternionf(pose.orientation_xyzw[3], pose.orientation_xyzw[0],
        pose.orientation_xyzw[1], pose.orientation_xyzw[2])
        .normalized();
}

Eigen::Vector3f VectorFromPose(const localization::Pose& pose)
{
    return Eigen::Vector3f(pose.translation_m[0], pose.translation_m[1], pose.translation_m[2]);
}

class RobotVioNode final : public rclcpp::Node
{
public:
    explicit RobotVioNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : rclcpp::Node("vio", options)
    {
        const auto manifest = declare_parameter<std::string>("replay_manifest", "");
        const auto ack_topic =
            declare_parameter<std::string>("replay_ack_topic", "/replay/vio/ack");
        const auto ready_topic =
            declare_parameter<std::string>("replay_ready_topic", "/replay/vio/ready");
        const auto imu_ack_topic =
            declare_parameter<std::string>("replay_imu_ack_topic", "/replay/vio/imu_ack");
        const auto pause_topic = declare_parameter<std::string>("replay_pause_topic", "");
        const double replay_timeout = declare_parameter<double>("replay_timeout_sec", 30.0);
        if (!manifest.empty())
        {
            if (!std::isfinite(replay_timeout) || replay_timeout <= 0.0)
                throw std::runtime_error("replay_timeout_sec must be finite and positive");
            replay_ack_pub_ = create_publisher<std_msgs::msg::String>(
                ack_topic, rclcpp::QoS(1).reliable().transient_local());
            replay_ready_pub_ = create_publisher<std_msgs::msg::String>(
                ready_topic, rclcpp::QoS(1).reliable().transient_local());
            replay_imu_ack_pub_ = create_publisher<std_msgs::msg::String>(
                imu_ack_topic, rclcpp::QoS(1).reliable().transient_local());
            try
            {
                std::ifstream input(manifest);
                replay_keys_ = ReadReplayManifest(input);
            }
            catch (const std::exception& error)
            {
                PublishReplayError(error.what());
                throw;
            }
        }
        const auto record_file = declare_parameter<std::string>("frame_record_file", "");
        const bool rotate_frame_record = declare_parameter<bool>("rotate_frame_record", false);
        const auto dma_audit_file = declare_parameter<std::string>("dma_audit_file", "");
        if (!dma_audit_file.empty())
        {
            const int fd = open(dma_audit_file.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
            if (fd < 0)
                throw std::runtime_error("dma_audit_file must be fresh with an existing parent");
            auto* file = fdopen(fd, "w");
            if (!file)
            {
                close(fd);
                throw std::runtime_error("Cannot open reserved DMA audit file");
            }
            dma_audit_file_.reset(file);
        }
        const int record_capacity = declare_parameter<int>("frame_record_queue_depth", 4096);
        if (record_capacity < 1 || record_capacity > 1048576)
            throw std::runtime_error("invalid frame_record_queue_depth");
        const std::string left_topic =
            declare_parameter<std::string>("left_topic", "/camera/left/frame_desc");
        const std::string right_topic =
            declare_parameter<std::string>("right_topic", "/camera/right/frame_desc");
        const std::string imu_topic =
            declare_parameter<std::string>("imu_topic", "/camera/imu/data_raw");
        const std::string calibration_file = declare_parameter<std::string>("calibration_file", "");
        const std::string imu_calibration_file =
            declare_parameter<std::string>("imu_calibration_file", "");
        world_frame_ = declare_parameter<std::string>("world_frame", "vio_world");
        rig_frame_ = declare_parameter<std::string>("rig_frame", "camera_rig");
        image_pose_topic_ = declare_parameter<std::string>("image_pose_topic", "/vio/pose/image");
        const bool publish_localization_image =
            declare_parameter<bool>("publish_localization_image", false);
        const auto localization_image_topic = declare_parameter<std::string>(
            "localization_image_topic", "/vio/localization/image_raw");
        const bool publish_right_localization_image =
            declare_parameter<bool>("publish_right_localization_image", false);
        const auto localization_right_image_topic = declare_parameter<std::string>(
            "localization_right_image_topic", "/vio/localization/right_image_raw");
        const int localization_image_period_ms =
            declare_parameter<int>("localization_image_min_period_ms", 500);
        if (localization_image_period_ms < 0)
            throw std::invalid_argument("localization_image_min_period_ms may not be negative");
        localization_image_period_ = std::chrono::milliseconds(localization_image_period_ms);
        if (publish_localization_image)
            localization_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
                localization_image_topic, rclcpp::SensorDataQoS().keep_last(1));
        if (publish_right_localization_image)
            localization_right_image_pub_ = create_publisher<sensor_msgs::msg::Image>(
                localization_right_image_topic, rclcpp::SensorDataQoS().keep_last(1));
        imu_pose_topic_ = declare_parameter<std::string>("imu_pose_topic", "/vio/pose/imu");
        gravity_topic_ = declare_parameter<std::string>("gravity_topic", "/vio/gravity");
        publish_static_gravity_fallback_ =
            declare_parameter<bool>("publish_static_gravity_fallback", true);
        gravity_static_min_samples_ = declare_parameter<int>("gravity_static_min_samples", 120);
        gravity_accel_tolerance_m_s2_ =
            declare_parameter<double>("gravity_accel_tolerance_m_s2", 0.75);
        gravity_gyro_threshold_rad_s_ =
            declare_parameter<double>("gravity_gyro_threshold_rad_s", 0.08);
        trajectory_topic_ = declare_parameter<std::string>("trajectory_topic", "/vio/trajectory");
        feature_topic_ = declare_parameter<std::string>("feature_topic", "/vio/features");
        publish_features_ = declare_parameter<bool>("publish_features", true);
        publish_frame_diagnostics_ = declare_parameter<bool>("publish_frame_diagnostics", false);
        if (publish_frame_diagnostics_ && !publish_features_)
            throw std::invalid_argument("publish_frame_diagnostics requires publish_features");
        pose_input_topic_ = declare_parameter<std::string>("pose_input_topic", "/vio/pose_inputs");
        publish_pose_inputs_ = declare_parameter<bool>("publish_pose_inputs", false);
        trajectory_max_length_ = declare_parameter<int>("trajectory_max_length", 2000);
        trajectory_publish_period_ms_ = declare_parameter<int>("trajectory_publish_period_ms", 100);
        visualization_publish_period_ms_ =
            declare_parameter<int>("visualization_publish_period_ms", 50);
        trajectory_line_width_ = declare_parameter<double>("trajectory_line_width", 0.012);
        camera_axis_length_ = declare_parameter<double>("camera_axis_length", 0.15);
        camera_axis_shaft_diameter_ =
            declare_parameter<double>("camera_axis_shaft_diameter", 0.012);
        const int sync_queue_depth = declare_parameter<int>("sync_queue_depth", 2);
        const int image_queue_depth = declare_parameter<int>("image_queue_depth", 1);
        const int image_width = declare_parameter<int>("image_width", 0);
        const int image_height = declare_parameter<int>("image_height", 0);
        use_imu_ = declare_parameter<bool>("use_imu", true);
        const double minimum_observation_depth_m =
            declare_parameter<double>("minimum_observation_depth_m", 0.0);
        minimum_observation_depth_m_ = ValidateMinimumObservationDepth(minimum_observation_depth_m);
        if (minimum_observation_depth_m_ > 0.0F)
        {
            RCLCPP_INFO(
                get_logger(), "Minimum observation depth: %.3fm", minimum_observation_depth_m);
        }
        const auto camera_config_file = declare_parameter<std::string>("camera_config_file", "");
        const int camera_fps = declare_parameter<int>("camera_fps", 0);
        // Keep the legacy standalone default; a supplied camera profile selects
        // its source-mode frequency unless a positive rate is explicitly given.
        double imu_frequency_hz =
            declare_parameter<double>("imu_frequency_hz", camera_config_file.empty() ? 600.0 : 0.0);
        if (camera_fps < 0)
        {
            throw std::runtime_error("camera_fps must be zero (JSON) or positive");
        }
        if (use_imu_ && imu_frequency_hz == 0.0)
        {
            if (camera_config_file.empty())
                throw std::runtime_error("automatic IMU frequency requires camera_config_file");
            imu_frequency_hz = camera_sdk::LoadImuFrequencyHz(camera_config_file, camera_fps);
        }
        enable_external_propagation_ =
            declare_parameter<bool>("enable_external_propagation", false);
        // The propagated pose is dead reckoning from the last accepted visual state.
        // Publish it only while that state is recent enough (0 disables the limit).
        propagation_max_age_ms_ = declare_parameter<double>("propagation_max_age_ms", 200.0);
        slam_enabled_ = declare_parameter<bool>("slam_enabled", false);
        slam_pose_topic_ = declare_parameter<std::string>("slam_pose_topic", "/slam/pose/image");
        slam_trajectory_topic_ =
            declare_parameter<std::string>("slam_trajectory_topic", "/slam/trajectory");
        slam_map_save_directory_ = declare_parameter<std::string>("slam_map_save_directory", "");
        if (declare_parameter<bool>("slam_trajectory_only", false))
            map_output_ = localization::MapOutput::kTrajectoryOnly;
        slam_map_load_directory_ = declare_parameter<std::string>("slam_map_load_directory", "");
        slam_local_frame_ = declare_parameter<std::string>("slam_local_frame", "slam_world");
        slam_map_frame_ = declare_parameter<std::string>("slam_map_frame", "map");
        publish_map_to_odom_tf_ = declare_parameter<bool>("publish_map_to_odom_tf", false);
        slam_save_timeout_sec_ = declare_parameter<double>("slam_save_timeout_sec", 60.0);
        const auto slam_record_file = declare_parameter<std::string>("slam_frame_record_file", "");
        const auto localization_audit_file =
            declare_parameter<std::string>("slam_localization_audit_file", "");
        const auto global_hint_topic =
            declare_parameter<std::string>("global_hint_topic", "/localization/global_hint");
        aliked_query_topic_ =
            declare_parameter<std::string>("aliked_query_topic", "/localization/aliked_query");
        aliked_query_min_features_ = static_cast<std::size_t>(declare_parameter<int>(
            "aliked_query_min_features", static_cast<int>(kAlikedQueryMinFeatures)));
        aliked_query_max_features_ = static_cast<std::size_t>(declare_parameter<int>(
            "aliked_query_max_features", static_cast<int>(kAlikedQueryMaxFeatures)));
        aliked_query_wait_ms_ =
            declare_parameter<int64_t>("aliked_query_wait_ms", kAlikedQueryWaitMs);
        aliked_query_cache_seconds_ =
            declare_parameter<double>("aliked_query_cache_seconds", kAlikedQueryCacheSeconds);
        aliked_query_cache_size_ = static_cast<std::size_t>(declare_parameter<int>(
            "aliked_query_cache_size", static_cast<int>(kAlikedQueryCacheSize)));
        if (aliked_query_wait_ms_ < 0 || aliked_query_wait_ms_ > 5000 ||
            aliked_query_cache_seconds_ <= 0.0 || aliked_query_cache_size_ == 0 ||
            aliked_query_min_features_ == 0 ||
            aliked_query_max_features_ < aliked_query_min_features_ ||
            aliked_query_max_features_ > kAlikedQueryMaxFeatures)
            throw std::runtime_error("aliked_query_* parameters must keep 1 <= min <= max <= 500, "
                                    "wait in [0, 5000] ms and a positive cache");
        const auto slam_status_topic =
            declare_parameter<std::string>("slam_status_topic", "/localization/slam_status");
        const auto slam_ready_topic =
            declare_parameter<std::string>("slam_ready_topic", "/localization/slam_ready");
        const int history_capacity = declare_parameter<int>("localization_history_capacity", 256);
        const auto history_bytes =
            declare_parameter<std::int64_t>("localization_history_max_bytes", 268435456);
        const int retention_ms = declare_parameter<int>("slam_retention_time_ms", 10000);
        localization_max_age_ns_ = static_cast<std::int64_t>(retention_ms) * 1000000LL;
        const int maximum_pending_keyframes =
            declare_parameter<int>("slam_maximum_pending_keyframes", 8);
        const int maximum_tracked_poses =
            declare_parameter<int>("slam_maximum_tracked_poses", 16384);
        const bool slam_sync_mode = declare_parameter<bool>("slam_sync_mode", false);
        const auto horizontal_radius = static_cast<float>(
            declare_parameter<double>("slam_localization_horizontal_radius", 0.5));
        const auto vertical_radius =
            static_cast<float>(declare_parameter<double>("slam_localization_vertical_radius", 0.5));
        localization_settings_.half_extent_m = {
            horizontal_radius, horizontal_radius, vertical_radius};
        if ((!slam_map_save_directory_.empty() || !slam_map_load_directory_.empty() ||
                !slam_record_file.empty() || publish_map_to_odom_tf_) &&
            !slam_enabled_)
            throw std::invalid_argument("SLAM map/recording/TF options require slam_enabled=true");
        if (map_output_ == localization::MapOutput::kTrajectoryOnly &&
            (!slam_sync_mode || slam_map_save_directory_.empty()))
            throw std::invalid_argument(
                "Trajectory export requires slam_sync_mode and a fresh save directory");
        if (!slam_map_save_directory_.empty() && !slam_map_load_directory_.empty())
            throw std::invalid_argument("Save and load use separate SLAM sessions");
        if (slam_enabled_ &&
            (slam_local_frame_.empty() || slam_map_frame_.empty() ||
                slam_map_frame_ == world_frame_ || slam_map_frame_ == rig_frame_ ||
                slam_map_frame_ == slam_local_frame_ || slam_local_frame_ == rig_frame_))
            throw std::invalid_argument("SLAM map/local/rig frames must be distinct");
        if (!std::isfinite(slam_save_timeout_sec_) || slam_save_timeout_sec_ <= 0.0 ||
            slam_save_timeout_sec_ > 3600.0 || history_capacity < 1 || history_capacity > 65536 ||
            history_bytes < 1 || history_bytes > 2147483648LL || retention_ms < 1 ||
            maximum_pending_keyframes < 1 || maximum_pending_keyframes > 1024 ||
            maximum_tracked_poses < 1 || maximum_tracked_poses > 1048576)
            throw std::invalid_argument("Invalid SLAM timeout/history/retention limits");
        for (float value : localization_settings_.half_extent_m)
            if (!std::isfinite(value) || value <= 0.0f)
                throw std::invalid_argument(
                    "SLAM localization search settings must be finite positive");

        const auto capabilities = localization::Session::GetCapabilities();
        const auto supports = [capabilities](localization::Capability capability)
        { return (capabilities & static_cast<std::uint64_t>(capability)) != 0; };
        if (!supports(localization::Capability::kStereo) ||
            (use_imu_ && !supports(localization::Capability::kInertial)) ||
            (slam_enabled_ && !supports(localization::Capability::kMapping)))
            throw std::runtime_error(
                "The selected VSLAM library lacks a required sensor or mapping capability");
        if (!slam_map_save_directory_.empty() &&
            !supports(localization::Capability::kMapPersistence))
            throw std::invalid_argument(
                "slam_map_save_directory requires a VSLAM backend with map persistence");
        if (!slam_map_load_directory_.empty() &&
            !supports(localization::Capability::kRelocalization))
            throw std::invalid_argument(
                "slam_map_load_directory requires a VSLAM backend with saved-map relocalization");

        if (!slam_map_save_directory_.empty() &&
            (std::filesystem::exists(slam_map_save_directory_) ||
                !std::filesystem::is_directory(
                    std::filesystem::path(slam_map_save_directory_).parent_path())))
            throw std::invalid_argument(
                "SLAM save directory must be fresh with an existing parent");
        if (!slam_map_load_directory_.empty() &&
            !std::filesystem::is_directory(slam_map_load_directory_))
            throw std::invalid_argument("SLAM load directory does not exist");
        if (!slam_map_load_directory_.empty())
            localization_history_ =
                std::make_unique<LocalizationHistory>(static_cast<std::size_t>(history_capacity),
                    static_cast<std::size_t>(history_bytes));
        if (!localization_audit_file.empty())
        {
            if (std::filesystem::exists(localization_audit_file))
                throw std::invalid_argument("SLAM localization audit file must be fresh");
            localization_audit_.open(localization_audit_file);
            localization_audit_ << "event,timestamp_ns,age_ns,elapsed_ms,success,detail\n";
            if (!localization_audit_)
                throw std::runtime_error("Cannot open SLAM audit CSV");
        }
        const int spacemit_vslam_verbosity = declare_parameter<int>("spacemit_vslam_verbosity", 0);
        if (calibration_file.empty())
        {
            throw std::runtime_error("calibration_file parameter is required");
        }
        if (sync_queue_depth < 2 || sync_queue_depth > 64)
        {
            throw std::runtime_error("sync_queue_depth must be in [2, 64]");
        }
        if (image_queue_depth < 1 || image_queue_depth > 64)
        {
            throw std::runtime_error("image_queue_depth must be in [1, 64]");
        }
        if (use_imu_ && (!(imu_frequency_hz > 0.0) || imu_frequency_hz > 5000.0))
        {
            throw std::runtime_error("imu_frequency_hz must be in (0, 5000]");
        }
        if (gravity_static_min_samples_ < 1 || gravity_static_min_samples_ > 10000 ||
            !(gravity_accel_tolerance_m_s2_ > 0.0) || !(gravity_gyro_threshold_rad_s_ > 0.0))
        {
            throw std::runtime_error("invalid static gravity fallback parameters");
        }
        if ((image_width == 0) != (image_height == 0) || image_width < 0 || image_height < 0)
        {
            throw std::runtime_error("image_width and image_height must both be zero or positive");
        }
        if (trajectory_max_length_ < 2 || trajectory_max_length_ > 100000)
        {
            throw std::runtime_error("trajectory_max_length must be in [2, 100000]");
        }
        if (trajectory_publish_period_ms_ < 0 || trajectory_publish_period_ms_ > 10000)
        {
            throw std::runtime_error("trajectory_publish_period_ms must be in [0, 10000]");
        }
        if (visualization_publish_period_ms_ < 0 || visualization_publish_period_ms_ > 10000 ||
            !(trajectory_line_width_ > 0.0) || !(camera_axis_length_ > 0.0) ||
            !(camera_axis_shaft_diameter_ > 0.0))
        {
            throw std::runtime_error("invalid visualization parameters");
        }

        const LoadedRig loaded = LoadRigCalibration(calibration_file, use_imu_, image_width,
            image_height, static_cast<float>(imu_frequency_hz), imu_calibration_file);
        imu_time_alignment_ = loaded.time_alignment;
        if (use_imu_)
        {
            RCLCPP_INFO(get_logger(),
                "Kalibr timing: cam0.timeshift_cam_imu=%" PRId64
                "ns (%s); VIO IMU timestamp = raw IMU timestamp - shift; image unchanged",
                imu_time_alignment_.GetShiftNs(),
                imu_time_alignment_.IsCalibrated() ? "calibrated" : "absent, zero");
            const localization::InertialCalibration& imu = loaded.rig.inertial_sensors.front();
            RCLCPP_INFO(get_logger(),
                "IMU calibration: source=%s gyro_noise=%.9g gyro_walk=%.9g "
                "accel_noise=%.9g accel_walk=%.9g runtime_rate=%.1fHz",
                loaded.imu_calibration_source.c_str(), imu.angular_noise.white_noise_density,
                imu.angular_noise.bias_random_walk, imu.linear_noise.white_noise_density,
                imu.linear_noise.bias_random_walk, imu_frequency_hz);
            if (loaded.imu_yaml_update_rate_hz > 0.0F &&
                std::abs(loaded.imu_yaml_update_rate_hz - imu_frequency_hz) > 1.0)
            {
                RCLCPP_WARN(get_logger(),
                    "IMU YAML update_rate=%.1fHz differs from runtime_rate=%.1fHz; "
                    "using runtime_rate because it describes the published stream",
                    loaded.imu_yaml_update_rate_hz, imu_frequency_hz);
            }
        }
        rig_from_imu_ = loaded.rig_from_imu;
        expected_image_width_ = loaded.rig.cameras[0].intrinsics.image.width_px;
        expected_image_height_ = loaded.rig.cameras[0].intrinsics.image.height_px;
        if (!supports(localization::Capability::kFeatures))
            publish_features_ = publish_pose_inputs_ = publish_frame_diagnostics_ = false;
        else if (!supports(localization::Capability::kQuality))
            publish_frame_diagnostics_ = false;
        if (!supports(localization::Capability::kPoseInputs))
            publish_pose_inputs_ = false;
        localization::Options session_configuration;
        session_configuration.input_mode =
            use_imu_ ? localization::InputMode::kStereoInertial : localization::InputMode::kStereo;
        session_configuration.verbosity = spacemit_vslam_verbosity;
        session_configuration.asynchronous_processing =
            declare_parameter<bool>("asynchronous_processing", true);
        session_configuration.allow_stationary_initialization =
            declare_parameter<bool>("enable_stationary_initialization", false);
        session_configuration.export_features = publish_features_;
        session_configuration.export_pose_inputs = publish_pose_inputs_;
        session_configuration.export_quality = publish_frame_diagnostics_;
        session_configuration.minimum_depth_m = minimum_observation_depth_m_;
        session_configuration.mapping.enabled = slam_enabled_;
        session_configuration.mapping.asynchronous = !slam_sync_mode;
        if (map_output_ == localization::MapOutput::kTrajectoryOnly)
        {
            // Finish each keyframe before acknowledging the replayed exposure. The
            // native writer performs final landmark and graph refinement on stop.
            session_configuration.asynchronous_keyframes = false;
            session_configuration.mapping.telemetry_directory =
                (std::filesystem::path(slam_map_save_directory_) / "pose_graph").string();
        }
        session_configuration.mapping.observation_retention_ms =
            static_cast<std::uint32_t>(retention_ms);
        session_configuration.mapping.pending_update_limit =
            static_cast<std::uint32_t>(maximum_pending_keyframes);
        session_configuration.mapping.trajectory_limit =
            static_cast<std::uint32_t>(maximum_tracked_poses);
        rig_config_ = loaded.rig;
        session_options_ = session_configuration;
        const bool start_enabled = declare_parameter<bool>("start_enabled", true);
        if (start_enabled)
            session_ = std::make_unique<localization::Session>(
                rig_config_, session_options_, map_output_);

        if (!record_file.empty())
        {
            frame_recorder_ = std::make_unique<FrameRecorder>(record_file,
                static_cast<std::size_t>(record_capacity), world_frame_, rig_frame_,
                rotate_frame_record);
            RCLCPP_INFO(get_logger(), "VIO frame recording: %s", record_file.c_str());
        }
        if (!slam_record_file.empty())
            slam_frame_recorder_ = std::make_unique<FrameRecorder>(slam_record_file,
                static_cast<std::size_t>(record_capacity), "dynamic-see-slam-localization-audit",
                rig_frame_);
        CreateOutputPublishers(slam_status_topic, slam_ready_topic);

        CreateInputSubscriptions(left_topic, right_topic, imu_topic, pause_topic, global_hint_topic,
            sync_queue_depth, image_queue_depth);

        InitializeMpp();

        enabled_.store(start_enabled);
        PublishTrackingMode(start_enabled ? "WAIT" : "STOPPED");
        if (slam_enabled_)
            PublishSlamStatus("WAITING", "native SLAM session ready");
        CreateEnableService();

        RCLCPP_INFO(get_logger(),
            "VIO ready: left=%s right=%s imu=%s image_pose=%s imu_pose=%s "
            "trajectory=%s features=%s pose_inputs=%s mode=%s image=%dx%d "
            "queues=input:%d sync:%d "
            "imu_rate=%.1fHz map=%s map_async=%s",
            left_topic.c_str(), right_topic.c_str(), imu_topic.c_str(), image_pose_topic_.c_str(),
            imu_pose_topic_.c_str(), trajectory_topic_.c_str(),
            publish_features_ ? feature_topic_.c_str() : "disabled",
            publish_pose_inputs_ ? pose_input_topic_.c_str() : "disabled",
            use_imu_ ? "stereo-inertial" : "stereo", expected_image_width_, expected_image_height_,
            image_queue_depth, sync_queue_depth, use_imu_ ? imu_frequency_hz : 0.0,
            slam_enabled_ ? "on" : "off",
            slam_enabled_ && session_configuration.mapping.asynchronous ? "on" : "off");
        StartReplayWatchdog(replay_timeout);

        // Last constructor operation: no later initialization failure can leave
        // a joinable discovery thread during construction unwinding.
        if (slam_ready_pub_)
            StartSlamReadiness();
    }

    ~RobotVioNode() override
    {
        enabled_.store(false);
        try
        {
            PublishSlamReady(false);
        }
        catch (const std::exception& error)
        {
            RCLCPP_DEBUG(get_logger(), "Native SLAM readiness shutdown publish: %s", error.what());
        }
        slam_graph_stop_.store(true);
        if (slam_graph_)
        {
            try
            {
                // Sets registered events under the graph mutex before waking
                // the CV, so stop cannot race the wait's predicate-to-block gap.
                slam_graph_->notify_graph_change();
            }
            catch (const std::exception& error)
            {
                // Humble notifies the CV before triggering the node guard;
                // a stopped-context guard failure does not lose the wakeup.
                RCLCPP_DEBUG(get_logger(), "Native SLAM graph stop notification: %s", error.what());
            }
        }
        if (slam_graph_thread_.joinable())
            slam_graph_thread_.join();
        if (slam_readiness_event_)
            get_node_waitables_interface()->remove_waitable(
                slam_readiness_event_, stereo_callback_group_);
        slam_readiness_event_.reset();
        localization_request_->Cancel();
        if (localization_event_)
            get_node_waitables_interface()->remove_waitable(
                localization_event_, stereo_callback_group_);
        localization_event_.reset();
        get_node_waitables_interface()->remove_waitable(tracking_event_, stereo_callback_group_);
        tracking_event_.reset();
        if (replay_ack_pub_ && !replay_failed_ && replay_position_ != replay_keys_.size())
            RCLCPP_ERROR(get_logger(), "Replay incomplete: consumed %zu of %zu targets",
                replay_position_, replay_keys_.size());
        pending_stereo_.Reset();  // Release imported DMA buffers before VB_Exit.
        // Input is stopped. Persist the map and its owned trajectory before
        // destroying the session, which waits for accepted task callbacks.
        FinalizeSlamMap();
        frame_recorder_.reset();  // Drain records after tracking has stopped.
        slam_frame_recorder_.reset();
        session_.reset();
        int vb_exit_result = 0, sys_exit_result = 0;
        if (vb_initialized_)
        {
            vb_exit_result = VB_Exit();
            vb_initialized_ = false;
        }
        if (sys_initialized_)
        {
            sys_exit_result = SYS_Exit();
            sys_initialized_ = false;
        }
        WriteDmaAudit(vb_exit_result, sys_exit_result);
    }

private:
    void CreateOutputPublishers(
        const std::string& slam_status_topic, const std::string& slam_ready_topic)
    {
        image_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            image_pose_topic_, rclcpp::SensorDataQoS().keep_last(32));
        tracking_mode_pub_ = create_publisher<std_msgs::msg::String>(
            declare_parameter<std::string>("tracking_mode_topic", "/vio/tracking_mode"),
            rclcpp::SensorDataQoS().keep_last(1));
        imu_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(
            imu_pose_topic_, rclcpp::SensorDataQoS().keep_last(64));
        gravity_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
            gravity_topic_, rclcpp::SensorDataQoS().keep_last(8));
        trajectory_pub_ = create_publisher<nav_msgs::msg::Path>(
            trajectory_topic_, rclcpp::SensorDataQoS().keep_last(4));
        visualization_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
            "/vio/visualization", rclcpp::QoS(4));
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        if (slam_enabled_)
        {
            slam_status_pub_ = create_publisher<std_msgs::msg::String>(
                slam_status_topic, rclcpp::QoS(1).reliable().transient_local());
            if (!slam_ready_topic.empty())
                slam_ready_pub_ = create_publisher<std_msgs::msg::Bool>(
                    slam_ready_topic, rclcpp::QoS(1).reliable().transient_local());
            slam_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(
                slam_pose_topic_, rclcpp::SensorDataQoS().keep_last(32));
            slam_trajectory_pub_ = create_publisher<nav_msgs::msg::Path>(
                slam_trajectory_topic_, rclcpp::SensorDataQoS().keep_last(4));
        }
        if (publish_features_)
        {
            feature_pub_ = create_publisher<common::msg::FeaturePointArray>(
                feature_topic_, rclcpp::SensorDataQoS().keep_last(4));
        }
        if (publish_pose_inputs_)
        {
            pose_input_pub_ = create_publisher<common::msg::FeaturePointArray>(
                pose_input_topic_, rclcpp::SensorDataQoS().keep_last(4));
        }
    }

    void CreateInputSubscriptions(const std::string& left_topic, const std::string& right_topic,
        const std::string& imu_topic, const std::string& pause_topic,
        const std::string& global_hint_topic, int sync_queue_depth, int image_queue_depth)
    {
        stereo_callback_group_ =
            create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        // Preserve IMU callback order without serializing it with image tracking.
        imu_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        tracking_event_ = std::make_shared<ExecutorEvent>(
            get_node_base_interface()->get_context(), [this]() { ProcessReadyStereo(); });
        get_node_waitables_interface()->add_waitable(tracking_event_, stereo_callback_group_);
        if (!slam_map_load_directory_.empty())
        {
            localization_event_ =
                std::make_shared<ExecutorEvent>(get_node_base_interface()->get_context(),
                    [this]() { ProcessLocalizationCompletion(); });
            get_node_waitables_interface()->add_waitable(
                localization_event_, stereo_callback_group_);
        }
        rclcpp::SubscriptionOptions stereo_options;
        stereo_options.callback_group = stereo_callback_group_;
        if (localization_history_)
            global_hint_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                global_hint_topic, rclcpp::QoS(1).reliable(),
                std::bind(&RobotVioNode::GlobalHintCallback, this, std::placeholders::_1),
                stereo_options);
        if (slam_enabled_ && !slam_map_load_directory_.empty())
        {
            aliked_feature_callback_group_ =
                create_callback_group(rclcpp::CallbackGroupType::Reentrant);
            rclcpp::SubscriptionOptions feature_options;
            feature_options.callback_group = aliked_feature_callback_group_;
            aliked_feature_sub_ = create_subscription<common::msg::AlikedQuery>(aliked_query_topic_,
                rclcpp::QoS(2).reliable(),
                std::bind(&RobotVioNode::AlikedFeatureCallback, this, std::placeholders::_1),
                feature_options);
        }
        rmw_qos_profile_t image_qos = rmw_qos_profile_sensor_data;
        image_qos.depth = static_cast<std::size_t>(image_queue_depth);
        const bool separate_stereo_ingress =
            declare_parameter<bool>("separate_stereo_ingress", true);
        if (replay_ack_pub_)
        {
            const auto qos = rclcpp::QoS(1).reliable();
            replay_left_sub_ = create_subscription<Frame>(
                left_topic, qos, [this](Frame::ConstSharedPtr frame) { ReplayImage(frame, true); },
                stereo_options);
            replay_right_sub_ = create_subscription<Frame>(
                right_topic, qos,
                [this](Frame::ConstSharedPtr frame) { ReplayImage(frame, false); }, stereo_options);
            if (!pause_topic.empty())
            {
                replay_pause_sub_ = create_subscription<std_msgs::msg::Bool>(pause_topic,
                    rclcpp::QoS(1).reliable().transient_local(),
                    std::bind(&RobotVioNode::ReplayPauseCallback, this, std::placeholders::_1),
                    stereo_options);
            }
        }
        else
        {
            // Keep both message_filters inputs serialized with each other, but
            // allow live ingestion while the tracking group is in Track().
            if (use_imu_ && separate_stereo_ingress)
            {
                ingress_group_ =
                    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
                stereo_options.callback_group = ingress_group_;
                RCLCPP_INFO(get_logger(), "VIO live stereo ingress uses a separate callback group");
            }
            left_sub_.subscribe(this, left_topic, image_qos, stereo_options);
            right_sub_.subscribe(this, right_topic, image_qos, stereo_options);
            sync_ = std::make_unique<message_filters::Synchronizer<StereoSyncPolicy>>(
                StereoSyncPolicy(sync_queue_depth), left_sub_, right_sub_);
            sync_->registerCallback(std::bind(
                &RobotVioNode::StereoCallback, this, std::placeholders::_1, std::placeholders::_2));
        }
        rclcpp::SubscriptionOptions imu_options;
        imu_options.callback_group = imu_callback_group_;
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic,
            replay_ack_pub_ ? rclcpp::QoS(2048).reliable()
                            : rclcpp::QoS(rclcpp::SensorDataQoS().keep_last(128)),
            std::bind(&RobotVioNode::ImuCallback, this, std::placeholders::_1), imu_options);
    }

    void InitializeMpp()
    {
        // Allow up to five seconds per stage for MPP startup.
        constexpr int kMppInitAttempts = 50;
        constexpr auto kMppInitRetryDelay = std::chrono::milliseconds(100);
        const auto init_with_retry = [=](S32 (*initialize)())
        {
            S32 result = -1;
            for (int attempt = 0; attempt < kMppInitAttempts; ++attempt)
            {
                result = initialize();
                if (result == 0)
                {
                    break;
                }
                std::this_thread::sleep_for(kMppInitRetryDelay);
            }
            return result;
        };
        const S32 sys_result = init_with_retry(SYS_Init);
        if (sys_result != 0)
        {
            throw std::runtime_error("SYS_Init failed for VIO: " + std::to_string(sys_result));
        }
        sys_initialized_ = true;
        const S32 vb_result = init_with_retry(VB_Init);
        if (vb_result != 0)
        {
            (void)SYS_Exit();
            sys_initialized_ = false;
            throw std::runtime_error("VB_Init failed for VIO: " + std::to_string(vb_result));
        }
        vb_initialized_ = true;
    }

    // Caller holds exclusive session ownership.
    void ClearTrackingSession()
    {
        PublishSlamReady(false);
        pending_stereo_.Reset();
        localization_request_->Cancel();
        if (localization_history_)
            localization_history_->Clear();
        localized_ = false;
        FinalizeSlamMap();
        session_.reset();
        feature_diagnostics_.Reset();
        imu_history_.clear();
        pending_imu_.clear();
        propagator_ = ImuPropagator{};
        propagation_reset_ns_.store(0, std::memory_order_relaxed);
        trajectory_poses_.clear();
        slam_trajectory_poses_.clear();
        loop_closure_timestamps_.clear();
        static_acceleration_sum_.setZero();
        static_acceleration_.setZero();
        static_gravity_samples_ = 0;
        static_gravity_ready_ = false;
        last_imu_timestamp_ = last_registered_imu_timestamp_ = 0;
        last_image_timestamp_ns_ = 0;
        tracked_frames_ = imu_samples_ = propagated_samples_ = 0;
        last_image_frame_index_ = 0;
        trajectory_published_ = slam_trajectory_published_ = visualization_published_ = false;
        map_from_odom_.setIdentity();
        external_alignment_ = false;
    }

    void CreateEnableService()
    {
        enable_service_ = create_service<std_srvs::srv::SetBool>("~/set_enabled",
            [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                std::shared_ptr<std_srvs::srv::SetBool::Response> res)
            {
                if (req->data == enabled_.load())
                {
                    res->success = true;
                    res->message = req->data ? "already enabled" : "already stopped";
                    return;
                }
                if (req->data && slam_save_attempted_)
                {
                    res->success = false;
                    res->message = "SLAM save session cannot be restarted into the same directory";
                    return;
                }
                enabled_.store(false);
                // All image, tracking and IMU callbacks take shared ownership.
                // Wait for in-flight image and inertial submissions before destroying the session.
                std::unique_lock<std::shared_mutex> lock(session_mutex_);
                ClearTrackingSession();
                try
                {
                    if (req->data)
                    {
                        session_ = std::make_unique<localization::Session>(
                            rig_config_, session_options_, map_output_);
                        session_start_ns_ = now().nanoseconds();
                        enabled_.store(true);
                    }
                    res->success = true;
                    res->message = req->data ? "fresh VIO session enabled" : "VIO session released";
                }
                catch (const std::exception& e)
                {
                    session_.reset();
                    res->success = false;
                    res->message = e.what();
                }
                RCLCPP_INFO(get_logger(), "set_enabled=%s: %s", req->data ? "true" : "false",
                    res->message.c_str());
                PublishTrackingMode(res->success ? (req->data ? "WAIT" : "STOPPED") : "ERROR");
                if (slam_enabled_)
                    PublishSlamStatus("WAITING", req->data ? "fresh session" : "session stopped");
                if (slam_readiness_event_)
                    slam_readiness_event_->Trigger();
            });
    }

    void StartReplayWatchdog(double replay_timeout_sec)
    {
        if (replay_ack_pub_)
        {
            replay_deadline_ = std::chrono::steady_clock::now() +
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(replay_timeout_sec));
            replay_timeout_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(replay_timeout_sec));
            replay_watchdog_ = create_wall_timer(
                std::chrono::seconds(1),
                [this]()
                {
                    if (!replay_failed_ && replay_imu_overflow_.load())
                    {
                        PublishReplayError(
                            "pending IMU capacity exceeded; pace replay IMU delivery");
                        return;
                    }
                    if (!replay_failed_ && !replay_paused_ &&
                        replay_position_ < replay_keys_.size() &&
                        std::chrono::steady_clock::now() >= replay_deadline_)
                        PublishReplayError("timeout waiting for target/IMU " +
                            replay_keys_[replay_position_].Text());
                },
                stereo_callback_group_);
            std_msgs::msg::String ready;
            ready.data = "ready";
            replay_ready_pub_->publish(ready);
        }
    }

    void WriteDmaAudit(int vb_exit_result, int sys_exit_result) noexcept
    {
        const auto& audit = *dma_import_audit_;
        const bool clean = audit.imports.load() == audit.release_calls.load() &&
            audit.import_failures.load() == 0 && audit.release_failures.load() == 0 &&
            audit.map_errors.load() == 0 && audit.cache_start_errors.load() == 0 &&
            audit.cache_end_errors.load() == 0 &&
            audit.cache_start_calls.load() == audit.cache_end_calls.load() &&
            audit.copies.load() == audit.cache_end_calls.load() && vb_exit_result == 0 &&
            sys_exit_result == 0;
        RCLCPP_INFO(get_logger(),
            "VIO DMA summary imports=%" PRIu64 " import_failures=%" PRIu64 " release_calls=%" PRIu64
            " release_failures=%" PRIu64 " map_errors=%" PRIu64 " cache_start_calls=%" PRIu64
            " cache_start_errors=%" PRIu64 " cache_end_calls=%" PRIu64 " cache_end_errors=%" PRIu64
            " copies=%" PRIu64 " vb_exit_result=%d sys_exit_result=%d clean=%s",
            audit.imports.load(), audit.import_failures.load(), audit.release_calls.load(),
            audit.release_failures.load(), audit.map_errors.load(), audit.cache_start_calls.load(),
            audit.cache_start_errors.load(), audit.cache_end_calls.load(),
            audit.cache_end_errors.load(), audit.copies.load(), vb_exit_result, sys_exit_result,
            clean ? "true" : "false");
        if (!clean)
            RCLCPP_ERROR(get_logger(), "VIO DMA audit failed; inspect ownership/cache/SDK counts");
        if (!dma_audit_file_)
            return;
        try
        {
            std::ostringstream output;
            output << "{\"schema\":\"SPACEMIT_ROBOT_VIO_DMA_AUDIT_V1\"";
            const auto field = [&](const char* name, std::uint64_t value)
            { output << ",\"" << name << "\":" << value; };
            field("imports", audit.imports.load());
            field("import_failures", audit.import_failures.load());
            field("release_calls", audit.release_calls.load());
            field("release_failures", audit.release_failures.load());
            field("map_errors", audit.map_errors.load());
            field("cache_start_calls", audit.cache_start_calls.load());
            field("cache_start_errors", audit.cache_start_errors.load());
            field("cache_end_calls", audit.cache_end_calls.load());
            field("cache_end_errors", audit.cache_end_errors.load());
            field("copies", audit.copies.load());
            output << ",\"vb_exit_result\":" << vb_exit_result
                    << ",\"sys_exit_result\":" << sys_exit_result
                    << ",\"clean\":" << (clean ? "true" : "false") << "}\n";
            const auto bytes = output.str();
            if (std::fwrite(bytes.data(), 1, bytes.size(), dma_audit_file_.get()) != bytes.size() ||
                std::fflush(dma_audit_file_.get()) != 0)
                throw std::runtime_error("Cannot write VIO DMA audit JSON");
            if (std::fclose(dma_audit_file_.release()) != 0)
                throw std::runtime_error("Cannot close VIO DMA audit JSON");
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(get_logger(), "%s", error.what());
        }
    }

    void StartSlamReadiness()
    {
        PublishSlamReady(false);
        slam_graph_ = get_node_graph_interface();
        slam_graph_event_ = slam_graph_->get_graph_event();
        slam_readiness_event_ = std::make_shared<ExecutorEvent>(
            get_node_base_interface()->get_context(), [this]() { CheckSlamReadiness(); });
        get_node_waitables_interface()->add_waitable(slam_readiness_event_, stereo_callback_group_);
        slam_graph_thread_ = std::thread(
            [this]()
            {
                try
                {
                    slam_readiness_event_->Trigger();
                    while (!slam_graph_stop_.load() && rclcpp::ok())
                    {
                        // Humble forwards this to condition_variable::wait_for.
                        // nanoseconds::max() overflows its now()+timeout deadline
                        // and can return immediately. A safe long wait re-arms
                        // on timeout; only a real graph event schedules readiness.
                        slam_graph_->wait_for_graph_change(
                            slam_graph_event_, std::chrono::hours(24));
                        if (slam_graph_stop_.load() || !rclcpp::ok())
                            break;
                        if (slam_graph_event_->check_and_clear())
                            slam_readiness_event_->Trigger();
                    }
                }
                catch (const std::exception& error)
                {
                    if (!slam_graph_stop_.load() && rclcpp::ok())
                        RCLCPP_ERROR(get_logger(), "Native SLAM readiness graph wait failed: %s",
                            error.what());
                }
            });
    }

    void PublishSlamReady(bool value)
    {
        if (!slam_ready_pub_)
            return;
        slam_ready_value_ = value;
        std_msgs::msg::Bool ready;
        ready.data = value;
        slam_ready_pub_->publish(ready);
    }

    void CheckSlamReadiness()
    {
        std::shared_lock<std::shared_mutex> session_lock(session_mutex_);
        const auto left = replay_ack_pub_ ? replay_left_sub_ : left_sub_.getSubscriber();
        const auto right = replay_ack_pub_ ? replay_right_sub_ : right_sub_.getSubscriber();
        const bool ready = enabled_.load() && session_ && slam_enabled_ && sys_initialized_ &&
            vb_initialized_ && left && right && left->get_publisher_count() > 0 &&
            right->get_publisher_count() > 0;
        if (ready != slam_ready_value_)
        {
            PublishSlamReady(ready);
            RCLCPP_INFO(
                get_logger(), "Native SLAM matched-input readiness=%s", ready ? "true" : "false");
        }
    }

    static Eigen::Isometry3d LocalizationPose(const localization::Pose& pose)
    {
        return vio::LocalizationPose(pose.translation_m[0], pose.translation_m[1],
            pose.translation_m[2], pose.orientation_xyzw[0], pose.orientation_xyzw[1],
            pose.orientation_xyzw[2], pose.orientation_xyzw[3]);
    }

    static localization::Pose NativePose(const Eigen::Isometry3d& pose)
    {
        localization::Pose result;
        const Eigen::Quaterniond q(pose.linear());
        result.translation_m = {static_cast<float>(pose.translation().x()),
            static_cast<float>(pose.translation().y()), static_cast<float>(pose.translation().z())};
        result.orientation_xyzw = {static_cast<float>(q.x()), static_cast<float>(q.y()),
            static_cast<float>(q.z()), static_cast<float>(q.w())};
        for (float value : result.translation_m)
            if (!std::isfinite(value))
                throw std::invalid_argument("Global hint translation exceeds native float range");
        return result;
    }

    static std::string OperationDetail(
        localization::OperationStatus status, const std::string& detail)
    {
        if (!detail.empty())
            return detail;
        switch (status)
        {
        case localization::OperationStatus::kSucceeded:
            return "Map operation completed";
        case localization::OperationStatus::kNotFound:
            return "Requested map data or pose was not found";
        case localization::OperationStatus::kUnsupported:
            return "The selected library does not support this map request";
        case localization::OperationStatus::kStaleObservation:
            return "Observation snapshot no longer has a usable tracking reference";
        case localization::OperationStatus::kFailed:
            return "Map operation failed";
        }
        return "Map operation returned an unknown status";
    }

    static std::string JsonQuote(const std::string& value)
    {
        std::ostringstream result;
        result << '"';
        for (unsigned char c : value)
            if (c == '"' || c == '\\')
                result << '\\' << static_cast<char>(c);
            else if (c < 0x20)
                result << "\\u" << std::hex << std::setw(4) << std::setfill('0')
                        << static_cast<unsigned>(c) << std::dec;
            else
                result << static_cast<char>(c);
        result << '"';
        return result.str();
    }

    void PublishSlamStatus(const std::string& state, const std::string& detail,
        std::int64_t timestamp_ns = 0, double elapsed_ms = 0.0)
    {
        if (slam_status_pub_)
        {
            std_msgs::msg::String message;
            message.data = state + ": " + detail + " timestamp_ns=" + std::to_string(timestamp_ns);
            slam_status_pub_->publish(message);
        }
        RCLCPP_INFO(get_logger(),
            "slam_localization %s: %s timestamp_ns=%" PRId64 " elapsed_ms=%.3f", state.c_str(),
            detail.c_str(), timestamp_ns, elapsed_ms);
        if (localization_audit_.is_open())
        {
            std::string escaped = detail;
            for (std::size_t at = 0; (at = escaped.find('"', at)) != std::string::npos; at += 2)
                escaped.insert(at, 1, '"');
            const auto age = timestamp_ns > 0 ? last_image_timestamp_ns_ - timestamp_ns : 0;
            localization_audit_ << state << ',' << timestamp_ns << ',' << age << ','
                                << std::setprecision(17) << elapsed_ms << ','
                                << (state == "LOCALIZED") << ",\"" << escaped << "\"\n";
            localization_audit_.flush();
            if (!localization_audit_)
                RCLCPP_ERROR(get_logger(), "SLAM localization audit write failed");
        }
    }

    void AlikedFeatureCallback(const common::msg::AlikedQuery::ConstSharedPtr message)
    {
        const auto timestamp_ns =
            static_cast<std::int64_t>(message->header.stamp.sec) * 1000000000LL +
            message->header.stamp.nanosec;
        if (timestamp_ns <= 0 || message->pixels_xy.size() % 2 != 0 ||
            message->descriptors.size() % kAlikedDescriptorValues != 0 ||
            message->pixels_xy.size() / 2 !=
                message->descriptors.size() / kAlikedDescriptorValues ||
            message->pixels_xy.size() / 2 > aliked_query_max_features_)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000, "Ignoring malformed ALIKED query feature packet");
            return;
        }
        {
            std::lock_guard<std::mutex> lock(aliked_feature_mutex_);
            aliked_features_[timestamp_ns] = message;
            const auto cache_ns = static_cast<std::int64_t>(aliked_query_cache_seconds_ * 1e9);
            const auto oldest_to_keep = timestamp_ns - cache_ns;
            while (!aliked_features_.empty() &&
                (aliked_features_.size() > aliked_query_cache_size_ ||
                    aliked_features_.begin()->first < oldest_to_keep))
                aliked_features_.erase(aliked_features_.begin());
        }
        aliked_feature_condition_.notify_all();
    }

    void GlobalHintCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr hint)
    {
        std::shared_lock<std::shared_mutex> session_lock(session_mutex_);
        if (!enabled_.load() || !session_ || !slam_enabled_ || localized_ ||
            localization_request_->IsBusy())
            return;
        const auto timestamp_ns = static_cast<std::int64_t>(hint->header.stamp.sec) * 1000000000LL +
            hint->header.stamp.nanosec;
        try
        {
            if (hint->header.frame_id != slam_map_frame_)
                throw std::invalid_argument("Global hint frame does not match slam_map_frame");
            const auto& p = hint->pose.position;
            const auto& q = hint->pose.orientation;
            const auto guess = vio::LocalizationPose(p.x, p.y, p.z, q.x, q.y, q.z, q.w);
            const auto* frame = localization_history_->Find(timestamp_ns);
            if (!frame)
                throw std::invalid_argument(
                    "Exact original hint timestamp is absent from bounded history");
            const auto age = last_image_timestamp_ns_ - timestamp_ns;
            if (age < 0 || age > localization_max_age_ns_)
                throw std::invalid_argument(
                    "Global hint timestamp exceeds the image history age limit");
            common::msg::AlikedQuery::ConstSharedPtr query_features;
            {
                std::unique_lock<std::mutex> lock(aliked_feature_mutex_);
                aliked_feature_condition_.wait_for(lock,
                    std::chrono::milliseconds(aliked_query_wait_ms_), [&]()
                    { return aliked_features_.find(timestamp_ns) != aliked_features_.end(); });
                const auto found = aliked_features_.find(timestamp_ns);
                if (found != aliked_features_.end())
                {
                    query_features = std::move(found->second);
                    aliked_features_.erase(found);
                }
            }
            if (!query_features)
                throw std::invalid_argument("matching ALIKED query features are not available");
            const auto feature_count = query_features->pixels_xy.size() / 2;
            if (query_features->descriptor_profile.empty() ||
                feature_count < aliked_query_min_features_ ||
                feature_count > aliked_query_max_features_ ||
                query_features->descriptors.size() != feature_count * kAlikedDescriptorValues)
                throw std::invalid_argument("ALIKED query packet has an invalid profile or shape");

            std::vector<localization::InputImage> images;
            for (std::uint32_t eye = 0; eye < 2; ++eye)
            {
                localization::InputImage image;
                image.pixels = eye ? frame->right.data() : frame->left.data();
                image.width = frame->width;
                image.height = frame->height;
                image.pitch = frame->width;
                image.timestamp_ns = timestamp_ns;
                image.camera_index = eye;
                images.push_back(image);
            }
            const auto begin = std::chrono::steady_clock::now();
            localization::RelocalizationRequest job;
            job.map.location = slam_map_load_directory_;
            job.observation = session_->CaptureObservation(images);
            if (job.observation.GetTimestampNs() != timestamp_ns)
                throw std::runtime_error("Observation snapshot does not match the hint timestamp");
            job.prior = localization::PosePrior{NativePose(guess)};
            job.search = localization_settings_;
            job.features.profile = query_features->descriptor_profile;
            job.features.features.reserve(feature_count);
            for (std::size_t index = 0; index < feature_count; ++index)
            {
                localization::LocalFeature feature;
                feature.pixel = {
                    query_features->pixels_xy[index * 2], query_features->pixels_xy[index * 2 + 1]};
                const auto begin =
                    query_features->descriptors.begin() + static_cast<std::ptrdiff_t>(index * 128);
                feature.descriptor.assign(begin, begin + 128);
                job.features.features.push_back(std::move(feature));
            }
            const auto generation = localization_request_->Begin(timestamp_ns);
            if (!generation)
                return;
            const auto request = localization_request_;
            const std::weak_ptr<ExecutorEvent> event = localization_event_;
            try
            {
                PublishSlamStatus("LOCALIZING", "saved-map localization queued", timestamp_ns);
                session_->Relocalize(job,
                    [request, event, generation = *generation, begin, timestamp_ns,
                        tracking_from_body = frame->tracking_from_body](
                        localization::LocalizationOutcome result)
                    {
                        LocalizationCompletion completion;
                        completion.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - begin)
                                                    .count();
                        completion.detail = OperationDetail(result.status, result.error);
                        try
                        {
                            if (result.status == localization::OperationStatus::kSucceeded)
                            {
                                if (result.source_timestamp_ns != timestamp_ns)
                                    throw std::runtime_error(
                                        "Localization result does not match the "
                                        "observation timestamp");
                                if (result.map_from_tracking)
                                    completion.map_from_tracking =
                                        RobotVioNode::LocalizationPose(*result.map_from_tracking);
                                else if (result.map_from_body && tracking_from_body)
                                {
                                    completion.external_alignment = true;
                                    completion.map_from_tracking =
                                        RobotVioNode::LocalizationPose(*result.map_from_body) *
                                        tracking_from_body->inverse();
                                }
                                else if (result.map_from_body)
                                {
                                    completion.requires_new_tracking = true;
                                }
                                else
                                    throw std::runtime_error(
                                        "Localization result has no tracking-to-map alignment");
                                completion.success = !completion.requires_new_tracking;
                                completion.detail = "saved-map localization succeeded";
                            }
                        }
                        catch (const std::exception& error)
                        {
                            completion.detail = error.what();
                        }
                        if (request->Complete(generation, std::move(completion)))
                            if (auto ready = event.lock())
                                try
                                {
                                    ready->Trigger();
                                }
                                catch (const std::exception&)
                                {
                                }
                    });
                const double preparation_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - begin)
                                                    .count();
                RCLCPP_INFO(get_logger(),
                    "localization_prepare timestamp_ns=%" PRId64 " elapsed=%.3fms",
                    static_cast<std::int64_t>(timestamp_ns), preparation_ms);
            }
            catch (...)
            {
                localization_request_->Cancel();
                throw;
            }
        }
        catch (const std::exception& error)
        {
            PublishSlamStatus("FAILED", error.what(), timestamp_ns);
        }
    }

    void ProcessLocalizationCompletion()
    {
        std::unique_lock<std::shared_mutex> session_lock(session_mutex_);
        const auto completion = localization_request_->Take();
        if (!completion || !enabled_.load() || !session_ || !slam_enabled_)
            return;
        if (completion->requires_new_tracking)
        {
            if (last_tracking_mode_ == "LOST" && !slam_map_load_directory_.empty() &&
                !replay_ack_pub_ && !recovery_attempted_)
            {
                recovery_attempted_ = true;
                enabled_.store(false);
                ClearTrackingSession();
                try
                {
                    session_ = std::make_unique<localization::Session>(
                        rig_config_, session_options_, map_output_);
                    session_start_ns_ = now().nanoseconds();
                    enabled_.store(true);
                    PublishTrackingMode("WAIT");
                    PublishSlamStatus("WAITING",
                        "verified map observation; restarting local tracking",
                        completion->timestamp_ns);
                    if (slam_readiness_event_)
                        slam_readiness_event_->Trigger();
                }
                catch (const std::exception& error)
                {
                    PublishTrackingMode("ERROR");
                    PublishSlamStatus("FAILED", error.what(), completion->timestamp_ns);
                }
            }
            else
                PublishSlamStatus("WAITING",
                    "verified observation; waiting for paired tracking pose",
                    completion->timestamp_ns);
            return;
        }
        if (completion->success)
        {
            map_from_odom_ = completion->map_from_tracking;
            external_alignment_ = completion->external_alignment;
            recovery_attempted_ = false;
            localized_ = true;
            // Existing local-world history must never be retagged as map poses.
            slam_trajectory_poses_.clear();
            slam_trajectory_published_ = false;
            localization_history_->Clear();
            if (publish_map_to_odom_tf_)
                PublishMapTransform(last_image_timestamp_ns_);
        }
        PublishSlamStatus(completion->success ? "LOCALIZED" : "FAILED", completion->detail,
            completion->timestamp_ns, completion->elapsed_ms);
    }

    void PublishMapTransform(std::int64_t timestamp_ns)
    {
        if (!localized_ || timestamp_ns <= 0)
            return;
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = rclcpp::Time(timestamp_ns);
        transform.header.frame_id = slam_map_frame_;
        transform.child_frame_id = world_frame_;
        transform.transform.translation.x = map_from_odom_.translation().x();
        transform.transform.translation.y = map_from_odom_.translation().y();
        transform.transform.translation.z = map_from_odom_.translation().z();
        const Eigen::Quaterniond q(map_from_odom_.linear());
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();
        tf_broadcaster_->sendTransform(transform);
    }

    void FinalizeSlamMap() noexcept
    {
        if (slam_map_save_directory_.empty() || slam_save_attempted_ || !session_ || !slam_enabled_)
            return;
        slam_save_attempted_ = true;

        struct SaveState
        {
            std::mutex mutex;
            std::condition_variable ready;
            bool done{}, success{}, canceled{};
            std::string detail;
            std::vector<localization::TimedPose> poses;
            std::vector<std::int64_t> admitted_stamps;
        };

        const auto state = std::make_shared<SaveState>();
        bool owns_directory = false;
        try
        {
            if (tracked_frames_ == 0)
                throw std::runtime_error("Cannot save an empty SLAM session");
            if (map_output_ == localization::MapOutput::kTrajectoryOnly)
            {
                // Finish loop verification and global PGO before exporting any poses.
                state->poses = session_->FinalizeTrajectory(&state->admitted_stamps);
                if (state->poses.empty())
                    throw std::runtime_error("Final pose graph has no keyframes");
                state->detail = "native export-refined keyframe trajectory";
                state->success = true;
            }
            else
            {
                session_->SaveMap(localization::MapExportRequest{slam_map_save_directory_},
                    [state](localization::SaveOutcome result)
                    {
                        std::lock_guard<std::mutex> lock(state->mutex);
                        if (state->canceled || state->done)
                            return;
                        state->success = result.status == localization::OperationStatus::kSucceeded;
                        state->detail = OperationDetail(result.status, result.error);
                        if (state->success)
                        {
                            state->poses = std::move(result.trajectory);
                            if (state->poses.empty())
                            {
                                state->success = false;
                                state->detail = "Persisted map trajectory snapshot is empty";
                            }
                            else
                                state->detail = "persisted map and trajectory snapshot";
                        }
                        state->done = true;
                        state->ready.notify_one();
                    });
                std::unique_lock<std::mutex> lock(state->mutex);
                const auto timeout = std::chrono::duration<double>(slam_save_timeout_sec_);
                if (!state->ready.wait_for(lock, timeout, [&]() { return state->done; }))
                {
                    state->canceled = true;
                    throw std::runtime_error("Timed out waiting for map export completion");
                }
                if (!state->success)
                    throw std::runtime_error(state->detail);
            }
            owns_directory = true;
            std::ofstream output(
                std::filesystem::path(slam_map_save_directory_) / "slam_poses.csv");
            output << "timestamp_ns,tx,ty,tz,qx,qy,qz,qw\n" << std::setprecision(17);
            std::int64_t previous = 0;
            for (const auto& stamped : state->poses)
            {
                if (stamped.timestamp_ns <= previous)
                    throw std::runtime_error("SLAM snapshot timestamps must strictly increase");
                (void)LocalizationPose(stamped.pose);
                previous = stamped.timestamp_ns;
                output << stamped.timestamp_ns;
                for (auto value : stamped.pose.translation_m)
                    output << ',' << value;
                for (auto value : stamped.pose.orientation_xyzw)
                    output << ',' << value;
                output << '\n';
            }
            output.close();
            if (!output)
                throw std::runtime_error("Cannot write SLAM pose snapshot");
            RCLCPP_INFO(get_logger(), "%s: %s poses=%zu",
                map_output_ == localization::MapOutput::kTrajectoryOnly
                    ? "Optimized trajectory saved" : "SLAM map saved",
                slam_map_save_directory_.c_str(), state->poses.size());
        }
        catch (const std::exception& error)
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->success = false;
            state->detail = error.what();
            RCLCPP_ERROR(get_logger(), "SLAM map save FAILED: %s", error.what());
        }
        try
        {
            if (!owns_directory)
                return;  // Do not write into an unrelated newly created directory.
            // JSON is emitted explicitly; YAML::Dump is not JSON serialization.
            std::ofstream output(
                std::filesystem::path(slam_map_save_directory_) / "slam_save_summary.json");
            output << "{\"success\":" << (state->success ? "true" : "false")
                    << ",\"pose_count\":" << state->poses.size()
                    << ",\"tracked_frames\":" << tracked_frames_ << ",\"complete_pose_history\":"
                    << (state->poses.size() == tracked_frames_ ? "true" : "false")
                    << ",\"world_frame\":" << JsonQuote(slam_map_frame_)
                    << ",\"world_epoch\":" << session_->GetStatus().world_epoch
                    << ",\"mapping_failures\":" << optional_work_failures_.load()
                    << ",\"gravity_timestamp_ns\":" << gravity_reference_ns_
                    << ",\"gravity_rig\":[" << std::setprecision(9) << gravity_reference_rig_[0]
                    << ',' << gravity_reference_rig_[1] << ',' << gravity_reference_rig_[2] << ']';
            if (!state->admitted_stamps.empty())
            {
                output << ",\"keyframe_stamps_ns\":[";
                for (std::size_t i = 0; i < state->admitted_stamps.size(); ++i)
                    output << (i ? "," : "") << state->admitted_stamps[i];
                output << ']';
            }
            for (const auto& metric : session_->GetMapStats().metrics)
                output << ',' << JsonQuote(metric.name) << ':' << metric.value;
            output << ",\"detail\":" << JsonQuote(state->detail)
                    << ",\"pose_snapshot\":\"optimized visual_map keyframe poses\"}\n";
            output.close();
            if (!output)
                RCLCPP_ERROR(get_logger(), "Cannot write SLAM save summary");
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR(get_logger(), "SLAM save summary failed: %s", error.what());
        }
    }

    void PublishReplayError(const std::string& reason)
    {
        replay_failed_ = true;
        {
            std::lock_guard<std::mutex> lock(stereo_pending_mutex_);
            pending_stereo_.Reset();
        }
        replay_left_.reset();
        replay_right_.reset();
        RCLCPP_ERROR(get_logger(), "Replay stopped: %s", reason.c_str());
        std_msgs::msg::String message;
        message.data = "error:" + reason;
        replay_ack_pub_->publish(message);
    }

    void ReplayPauseCallback(const std_msgs::msg::Bool::ConstSharedPtr& message)
    {
        if (replay_failed_)
            return;
        if (message->data)
        {
            bool pending;
            {
                std::lock_guard<std::mutex> lock(stereo_pending_mutex_);
                pending = static_cast<bool>(pending_stereo_);
            }
            if (pending || replay_pair_pending_ || replay_left_ || replay_right_)
            {
                // A pause applies only between acknowledged targets, never to missing IMU/eyes.
                replay_paused_ = false;
                RCLCPP_WARN(get_logger(), "Ignoring replay pause while a target is pending");
                return;
            }
            replay_paused_ = true;
            return;
        }
        replay_paused_ = false;
        replay_deadline_ = std::chrono::steady_clock::now() + replay_timeout_;
    }

    void ReplayImage(const Frame::ConstSharedPtr& frame, bool left)
    {
        if (replay_failed_)
            return;
        if (replay_paused_)
        {
            // Resume and image subscriptions can be selected in either order by the executor.
            replay_paused_ = false;
            replay_deadline_ = std::chrono::steady_clock::now() + replay_timeout_;
        }
        try
        {
            if (frame->header.stamp.sec < 0 || frame->header.stamp.nanosec >= 1000000000U)
                throw std::runtime_error("invalid replay descriptor timestamp");
            const ReplayKey key{frame->frame_index,
                static_cast<std::int64_t>(frame->header.stamp.sec) * 1000000000LL +
                    frame->header.stamp.nanosec};
            if (replay_position_ >= replay_keys_.size())
                throw std::runtime_error("unexpected descriptor after manifest end: " + key.Text());
            if (!(key == replay_keys_[replay_position_]))
                throw std::runtime_error("unexpected/missing target: expected " +
                    replay_keys_[replay_position_].Text() + " received " + key.Text());
            auto& slot = left ? replay_left_ : replay_right_;
            if (slot || replay_pair_pending_)
                throw std::runtime_error("duplicate or overlapping target: " + key.Text());
            slot = frame;
            if (replay_left_ && replay_right_)
            {
                replay_pair_pending_ = true;
                StereoCallback(replay_left_, replay_right_);
                replay_left_.reset();
                replay_right_.reset();
            }
        }
        catch (const std::exception& error)
        {
            PublishReplayError(error.what());
        }
        catch (...)
        {
            PublishReplayError("unknown image enqueue exception");
        }
    }

    void RecordFrame(const FrameRecord& record)
    {
        if (frame_recorder_ && !frame_recorder_->Enqueue(record))
        {
            replay_record_failed_ = true;
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                "VIO recording incomplete: dropped=%lu write_failed=%s",
                static_cast<unsigned long>(frame_recorder_->Dropped()),
                frame_recorder_->Failed() ? "true" : "false");
        }
    }

    void ImuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr message)
    {
        if (!enabled_.load())
            return;
        std::shared_lock<std::shared_mutex> session_lock(session_mutex_);
        if (!enabled_.load())
            return;
        if (!use_imu_)
        {
            return;
        }
        const std::int64_t raw_timestamp_ns =
            static_cast<std::int64_t>(message->header.stamp.sec) * 1000000000LL +
            static_cast<std::int64_t>(message->header.stamp.nanosec);
        // The session gate and replay receipt watermark remain in source time.
        if (message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1000000000U ||
            raw_timestamp_ns <= session_start_ns_)
        {
            return;
        }
        std::int64_t timestamp_ns;
        try
        {
            timestamp_ns = imu_time_alignment_.ImuToCamera(raw_timestamp_ns);
        }
        catch (const std::exception& error)
        {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
            return;
        }

        localization::InertialSample measurement;
        measurement.timestamp_ns = timestamp_ns;
        measurement.acceleration_m_s2 = {static_cast<float>(message->linear_acceleration.x),
            static_cast<float>(message->linear_acceleration.y),
            static_cast<float>(message->linear_acceleration.z)};
        measurement.angular_velocity_rad_s = {static_cast<float>(message->angular_velocity.x),
            static_cast<float>(message->angular_velocity.y),
            static_cast<float>(message->angular_velocity.z)};

        ImuSample sample{timestamp_ns,
            Eigen::Vector3f(measurement.acceleration_m_s2[0], measurement.acceleration_m_s2[1],
                measurement.acceleration_m_s2[2]),
            Eigen::Vector3f(measurement.angular_velocity_rad_s[0],
                measurement.angular_velocity_rad_s[1], measurement.angular_velocity_rad_s[2])};
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            if (timestamp_ns <= last_imu_timestamp_)
            {
                return;
            }
            last_imu_timestamp_ = timestamp_ns;
            if (rotation_bridge_enabled_ && !replay_ack_pub_)
            {
                rotation_history_.Append(timestamp_ns, sample.angular_velocity.x(),
                    sample.angular_velocity.y(), sample.angular_velocity.z());
            }
            imu_history_.push_back(sample);
            pending_imu_.push_back(sample);
            const float acceleration_error = std::abs(sample.acceleration.norm() - kGravityMps2);
            if (publish_static_gravity_fallback_ &&
                acceleration_error <= gravity_accel_tolerance_m_s2_ &&
                sample.angular_velocity.norm() <= gravity_gyro_threshold_rad_s_)
            {
                if (static_gravity_samples_ < gravity_static_min_samples_)
                {
                    static_acceleration_sum_ += sample.acceleration;
                    ++static_gravity_samples_;
                }
            }
            else if (!static_gravity_ready_)
            {
                static_acceleration_sum_.setZero();
                static_gravity_samples_ = 0;
            }
            if (!static_gravity_ready_ && static_gravity_samples_ >= gravity_static_min_samples_)
            {
                static_acceleration_ =
                    static_acceleration_sum_ / static_cast<float>(static_gravity_samples_);
                static_gravity_ready_ = true;
            }
            while (imu_history_.size() > 2048)
            {
                imu_history_.pop_front();
            }
            while (pending_imu_.size() > 2048)
            {
                if (replay_ack_pub_)
                    replay_imu_overflow_.store(true);
                pending_imu_.pop_front();
            }
            ++imu_samples_;
        }

        PropagatedState state;
        {
            std::lock_guard<std::mutex> lock(propagation_mutex_);
            propagator_.Integrate(sample);
            state = propagator_.GetState();
        }
        if (state.valid)
        {
            const std::int64_t reset_ns = propagation_reset_ns_.load(std::memory_order_relaxed);
            const bool fresh = reset_ns != 0 && sample.timestamp_ns >= reset_ns &&
                (propagation_max_age_ms_ <= 0.0 ||
                    static_cast<double>(sample.timestamp_ns - reset_ns) <=
                        propagation_max_age_ms_ * 1.0e6);
            if (fresh)
            {
                ++propagated_samples_;
                PublishPropagatedPose(state);
            }
            else
            {
                ++propagated_stale_samples_;
            }
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "imu samples=%" PRIu64 " propagated=%" PRIu64 " stale=%" PRIu64, imu_samples_,
            propagated_samples_, propagated_stale_samples_);
        WakeReadyStereo();
        if (replay_imu_ack_pub_)
        {
            std_msgs::msg::String ack;
            ack.data = std::to_string(raw_timestamp_ns);
            replay_imu_ack_pub_->publish(ack);
        }
    }

    bool IsStereoReadyLocked() const
    {
        if (pending_stereo_.adaptive.IsReady())
            return last_imu_timestamp_ >= pending_stereo_.adaptive.LatestStampNs();
        if (!pending_stereo_.single)
            return false;
        const auto& stamp = pending_stereo_.single->left->header.stamp;
        const auto timestamp = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
        return !use_imu_ || last_imu_timestamp_ >= timestamp;
    }

    void WakeReadyStereo()
    {
        bool ready;
        {
            std::scoped_lock lock(stereo_pending_mutex_, imu_mutex_);
            ready = IsStereoReadyLocked();
        }
        if (ready)
        {
            tracking_event_->Trigger();
        }
    }

    void ProcessReadyStereo()
    {
        if (!enabled_.load())
            return;
        std::shared_lock<std::shared_mutex> session_lock(session_mutex_);
        if (!enabled_.load())
            return;
        if (replay_ack_pub_ && replay_imu_overflow_.load())
        {
            if (!replay_failed_)
                PublishReplayError("pending IMU capacity exceeded");
            return;
        }
        std::unique_ptr<PendingStereo> frame;
        bool bridge_selected = false;
        std::unique_ptr<PendingStereo> retired_candidate;
        {
            std::scoped_lock lock(stereo_pending_mutex_, imu_mutex_);
            if (!IsStereoReadyLocked())
                return;
            auto& queue = pending_stereo_.adaptive;
            if (queue.IsReady())
            {
                queue.Refresh(rotation_history_);
                auto result = queue.Take(std::chrono::steady_clock::now());
                bridge_selected = result.bridge;
                frame = std::move(result.selected.pair);
                retired_candidate = std::move(result.retired.pair);
            }
            else
            {
                frame = std::move(pending_stereo_.single);
            }
        }
        // A selected bridge leaves the newest import pending. Recheck its
        // IMU coverage after ProcessStereo, not on the next image callback.
        retired_candidate.reset();
        // Pair the actual dequeue with the return of ProcessStereo. Neither
        // event implies fusion; correlate the same stamp with SDK metrics.
        const bool trace_dispatch = !replay_ack_pub_ &&
            rcutils_logging_logger_is_enabled_for(
                get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
        const auto dispatch_start = trace_dispatch ? std::chrono::steady_clock::now()
                                                    : std::chrono::steady_clock::time_point{};
        if (trace_dispatch)
        {
            const auto& stamp = frame->left->header.stamp;
            RCLCPP_DEBUG(get_logger(),
                "VIO_QUEUE take frame=%u stamp=%d.%09u steady_ns=%lld bridge=%d",
                frame->left->frame_index, stamp.sec, stamp.nanosec,
                static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                    dispatch_start.time_since_epoch())
                        .count()),
                static_cast<int>(bridge_selected));
        }
        bool track_attempted = false;
        bool track_error_recorded = false;
        std::string failure;
        if (!replay_ack_pub_)
        {
            // Preserve realtime exception handling, including propagation of unknown errors.
            ProcessStereo(*frame, track_attempted, track_error_recorded, failure);
            if (bridge_selected)
                WakeReadyStereo();
            if (trace_dispatch)
            {
                const auto& stamp = frame->left->header.stamp;
                RCLCPP_DEBUG(get_logger(),
                    "VIO_QUEUE return frame=%u stamp=%d.%09u elapsed_us=%lld attempted=%d "
                    "error_recorded=%d",
                    frame->left->frame_index, stamp.sec, stamp.nanosec,
                    static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - dispatch_start)
                            .count()),
                    static_cast<int>(track_attempted), static_cast<int>(track_error_recorded));
            }
            return;
        }
        try
        {
            ProcessStereo(*frame, track_attempted, track_error_recorded, failure);
        }
        catch (const std::exception& error)
        {
            failure = error.what();
        }
        catch (...)
        {
            failure = "unknown processing exception";
        }
        // Only the exception from Track itself is an attempted, recorded outcome.
        // Enqueue/write failure below still takes precedence over acknowledgement.
        if (track_error_recorded)
            failure.clear();
        frame.reset();  // Release both imports before acknowledging the producer.
        if (replay_ack_pub_)
        {
            if (replay_imu_overflow_.load())
                failure = "pending IMU capacity exceeded";
            if (replay_record_failed_ || (frame_recorder_ && frame_recorder_->Failed()))
                failure = "Track record enqueue/write failed";
            // A SLAM replay needs a usable map as well as local tracking. Report
            // the first failed mapping step before acknowledging another exposure.
            if (slam_frame_recorder_ &&
                (slam_frame_recorder_->Failed() || slam_frame_recorder_->Dropped() ||
                    optional_work_failures_.load()))
                failure = "SLAM mapping or recording failed";
            if (!failure.empty() || !track_attempted)
            {
                PublishReplayError(failure.empty() ? "processing returned before Track" : failure);
                return;
            }
            std_msgs::msg::String ack;
            ack.data = replay_keys_.at(replay_position_).Text();
            ++replay_position_;
            replay_pair_pending_ = false;
            replay_deadline_ = std::chrono::steady_clock::now() + replay_timeout_;
            replay_ack_pub_->publish(ack);
        }
    }

    void StereoCallback(const Frame::ConstSharedPtr& left, const Frame::ConstSharedPtr& right)
    {
        if (!enabled_.load())
            return;
        std::shared_lock<std::shared_mutex> session_lock(session_mutex_);
        if (!enabled_.load())
            return;
        const auto stamp = static_cast<std::int64_t>(left->header.stamp.sec) * 1000000000LL +
            left->header.stamp.nanosec;
        if (stamp <= session_start_ns_)
            return;
        if (left->frame_index != right->frame_index || left->header.stamp != right->header.stamp)
        {
            if (replay_ack_pub_)
            {
                PublishReplayError("mismatched stereo pair");
                return;
            }
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "dropping mismatched stereo pair left=%u right=%u", left->frame_index,
                right->frame_index);
            return;
        }
        try
        {
            // Retain real VB references, not just descriptors, while waiting for IMU.
            auto frame =
                std::make_unique<PendingStereo>(left, right, dma_import_audit_, get_logger());
            const bool trace_enqueue = !replay_ack_pub_ &&
                rcutils_logging_logger_is_enabled_for(
                    get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
            std::chrono::steady_clock::time_point queued_at{};
            if (rotation_bridge_enabled_ && use_imu_ && !replay_ack_pub_)
            {
                std::scoped_lock lock(stereo_pending_mutex_, imu_mutex_);
                queued_at = std::chrono::steady_clock::now();
                auto& queue = pending_stereo_.adaptive;
                queue.Refresh(rotation_history_);
                auto retired =
                    queue.Push({std::move(frame), stamp, queued_at, rotation_history_.At(stamp)});
                frame = std::move(retired.pair);
            }
            else
            {
                std::lock_guard<std::mutex> lock(stereo_pending_mutex_);
                if (replay_ack_pub_ && pending_stereo_)
                    throw std::runtime_error("replay cannot replace a pending target");
                pending_stereo_.single.swap(frame);
                if (trace_enqueue)
                    queued_at = std::chrono::steady_clock::now();
            }
            // Copy metadata only. Do not retain a displaced DMA import while
            // logging or waking the worker. Frame index zero is valid.
            const bool replaced = static_cast<bool>(frame);
            const auto retired_index = replaced ? frame->left->frame_index : 0u;
            frame.reset();
            WakeReadyStereo();
            if (trace_enqueue)
            {
                RCLCPP_DEBUG(get_logger(),
                    "VIO_QUEUE enqueue frame=%u stamp=%d.%09u steady_ns=%lld replaced=%d "
                    "retired_frame=%u",
                    left->frame_index, left->header.stamp.sec, left->header.stamp.nanosec,
                    static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                        queued_at.time_since_epoch())
                            .count()),
                    static_cast<int>(replaced), retired_index);
            }
        }
        catch (const std::exception& error)
        {
            if (replay_ack_pub_)
                PublishReplayError(error.what());
            else
                RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                    "VIO stereo enqueue failed: %s", error.what());
        }
    }

    // Tracking already published the local pose. Optional mapping failures
    // leave that result and the active relocalization state intact.
    void HandleSlamResult(const PendingStereo& frame, std::int64_t timestamp_ns,
        const localization::TrackingResult& frame_result)
    {
        const auto& left = frame.left;
        const auto& estimate = frame_result.image_pose;
        localization::Pose slam_pose;
        bool slam_pose_valid = false;
        try
        {
            // The SDK deliberately skips the mapper for open-loop predictions
            // and rejected inertial updates. Keep the local pose out of the map.
            const bool prediction_only = frame_result.visual_only_fallback ||
                (use_imu_ && frame_result.imu && !frame_result.imu_fusion_active);
            if (slam_enabled_ && estimate.tracking_from_body &&
                (!prediction_only || frame_result.map_pose || !frame_result.map_error.empty()))
            {
                if (!frame_result.map_error.empty())
                    throw std::runtime_error(frame_result.map_error);
                if (!frame_result.map_pose)
                    throw std::runtime_error("Mapping did not return a pose");
                slam_pose = *frame_result.map_pose;
                slam_pose_valid = true;
                if (frame_result.imu_fusion_active && frame_result.gravity &&
                    !gravity_reference_ns_)
                {
                    // Store gravity in the rig frame. The final optimized pose at this
                    // exposure rotates it into the saved visual map's coordinate system.
                    gravity_reference_ns_ = timestamp_ns;
                    gravity_reference_rig_ = *frame_result.gravity;
                }
                const double slam_ms = frame_result.map_submit_ms;
                UpdateMapMetrics(slam_ms);
                if (localized_ && external_alignment_)
                    slam_pose =
                        NativePose(map_from_odom_ * LocalizationPose(*estimate.tracking_from_body));
                else if (localized_ && !localization_request_->IsBusy())
                    map_from_odom_ = LocalizationPose(slam_pose) *
                        LocalizationPose(*estimate.tracking_from_body).inverse();
                if (slam_frame_recorder_ && !localization_request_->IsBusy())
                {
                    FrameRecord record;
                    record.source_frame_index = left->frame_index;
                    record.image_timestamp_ns = record.estimate_timestamp_ns = timestamp_ns;
                    record.status = FrameRecord::Status::kOk;
                    for (std::size_t i = 0; i < 3; ++i)
                        record.translation[i] = slam_pose.translation_m[i];
                    for (std::size_t i = 0; i < 4; ++i)
                        record.quaternion_xyzw[i] = slam_pose.orientation_xyzw[i];
                    record.track_duration_ms = slam_ms;
                    if (!slam_frame_recorder_->Enqueue(record))
                        RCLCPP_ERROR(get_logger(), "SLAM live frame recording failed/dropped");
                }
            }
            if (slam_pose_valid && !localization_request_->IsBusy())
            {
                PublishSlamPose(timestamp_ns, slam_pose);
                if (publish_map_to_odom_tf_)
                    PublishMapTransform(estimate.timestamp_ns);
            }
            if (localization_history_ && !localized_)
            {
                const auto copy_start = std::chrono::steady_clock::now();
                try
                {
                    const auto pixels = static_cast<std::uint64_t>(left->width) * left->height;
                    if (pixels > localization_history_->MaximumBytes() / 2)
                        throw std::runtime_error(
                            "Stereo pair exceeds localization history byte limit");
                    LocalizationStereo saved;
                    saved.timestamp_ns = timestamp_ns;
                    saved.source_frame_index = left->frame_index;
                    if (estimate.tracking_from_body && estimate.timestamp_ns == timestamp_ns)
                        saved.tracking_from_body = LocalizationPose(*estimate.tracking_from_body);
                    saved.width = left->width;
                    saved.height = left->height;
                    saved.left = frame.left_buffer.CopyY(*left);
                    saved.right = frame.right_buffer.CopyY(*frame.right);
                    if (!localization_history_->Push(std::move(saved)))
                        throw std::runtime_error("Localization history rejected stereo pair");
                    const double copy_ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - copy_start)
                                                .count();
                    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                        "localization_history_copy frame=%u elapsed=%.3fms", left->frame_index,
                        copy_ms);
                }
                catch (const std::exception& error)
                {
                    PublishSlamStatus("FAILED", error.what(), timestamp_ns);
                }
            }
        }
        catch (const std::exception& error)
        {
            const auto failures = optional_work_failures_.fetch_add(1) + 1;
            if (failures == 1 || failures % 20 == 0)
            {
                // A silent catch used to leave the last pose on display while
                // the optional work kept failing; surface it instead.
                PublishSlamStatus("DEGRADED",
                    std::string("optional SLAM/localization work failed (") +
                        std::to_string(failures) + " times): " + error.what());
            }
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                "Optional SLAM/localization work failed: %s", error.what());
            // This is not a native localization completion. Preserve the
            // request/map state instead of restarting global queries while
            // localized_ or an in-flight native request is still active.
        }
    }

    // The caller serializes stereo work and holds shared session ownership.
    // It owns both DMA imports through this call and releases them before replay ACK.
    // Replay uses track_attempted to distinguish early drops and track_error_recorded
    // to acknowledge recorded tracking failures. Other exceptions set failure.
    void ProcessStereo(const PendingStereo& frame, bool& track_attempted,
        bool& track_error_recorded, std::string& failure)
    {
        const auto& left = frame.left;
        const auto& right = frame.right;
        const auto& left_buffer = frame.left_buffer;
        const auto& right_buffer = frame.right_buffer;
        try
        {
            if (left->plane_num == 0 || right->plane_num == 0 || left->width == 0 ||
                left->height == 0 || right->width != left->width || right->height != left->height)
            {
                throw std::runtime_error("invalid stereo MPP descriptor");
            }
            if (static_cast<int>(left->width) != expected_image_width_ ||
                static_cast<int>(left->height) != expected_image_height_)
            {
                throw std::runtime_error("stereo descriptor size does not match the "
                                        "configured Kalibr scale");
            }
            const std::int64_t timestamp_ns =
                static_cast<std::int64_t>(left->header.stamp.sec) * 1000000000LL +
                static_cast<std::int64_t>(left->header.stamp.nanosec);
            std::vector<localization::InputImage> images;
            images.push_back(MakeImage(left_buffer.Address(), *left, timestamp_ns, 0));
            images.push_back(MakeImage(right_buffer.Address(), *right, timestamp_ns, 1));

            const auto start = std::chrono::steady_clock::now();
            localization::TrackingResult frame_result;
            localization::PoseEstimate estimate;
            std::vector<localization::FeatureObservation> observations;
            std::vector<localization::FeatureObservation> pose_input_observations;
            localization::FrameQuality frame_diagnostics;
            std::vector<ImuSample> registered_imu;
            {
                std::lock_guard<std::mutex> lock(imu_mutex_);
                while (!pending_imu_.empty() && pending_imu_.front().timestamp_ns <= timestamp_ns)
                {
                    const ImuSample sample = pending_imu_.front();
                    pending_imu_.pop_front();
                    registered_imu.push_back(sample);
                }
            }
            const auto registration_start = std::chrono::steady_clock::now();
            {
                std::lock_guard<std::mutex> lock(odometry_mutex_);
                if (timestamp_ns <= last_image_timestamp_ns_)
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                        "dropping non-monotonic stereo timestamp at frame=%u", left->frame_index);
                    return;
                }
                for (const auto& sample : registered_imu)
                {
                    if (sample.timestamp_ns <= last_registered_imu_timestamp_)
                    {
                        continue;
                    }
                    try
                    {
                        localization::InertialSample measurement;
                        measurement.timestamp_ns = sample.timestamp_ns;
                        measurement.acceleration_m_s2 = {sample.acceleration.x(),
                            sample.acceleration.y(), sample.acceleration.z()};
                        measurement.angular_velocity_rad_s = {sample.angular_velocity.x(),
                            sample.angular_velocity.y(), sample.angular_velocity.z()};
                        session_->SubmitImu(measurement);
                        last_registered_imu_timestamp_ = sample.timestamp_ns;
                    }
                    catch (const std::exception& error)
                    {
                        if (replay_ack_pub_)
                            throw;
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                            "IMU submission failed: %s", error.what());
                    }
                }
                const auto track_start = std::chrono::steady_clock::now();
                FrameRecord record;
                record.source_frame_index = left->frame_index;
                record.image_timestamp_ns = timestamp_ns;
                try
                {
                    track_attempted = true;
                    frame_result = session_->Process(images);
                    estimate = frame_result.image_pose;
                    frame_diagnostics = frame_result.diagnostics;
                }
                catch (...)
                {
                    feature_diagnostics_.Reset();
                    record.track_duration_ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - track_start)
                                                    .count();
                    RecordFrame(record);
                    track_error_recorded = true;
                    PublishTrackingMode("ERROR", left->frame_index, timestamp_ns);
                    throw;
                }
                const auto track_end = std::chrono::steady_clock::now();
                PublishTrackingMode(
                    TrackingModeLabel(estimate.tracking_from_body.has_value(), use_imu_,
                        use_imu_ && estimate.tracking_from_body && frame_result.imu_fusion_active,
                        frame_result.imu.has_value(), frame_result.visual_only_fallback),
                    left->frame_index, timestamp_ns);
                if (frame_recorder_)
                {
                    record.estimate_timestamp_ns = estimate.timestamp_ns;
                    record.status = estimate.tracking_from_body ? FrameRecord::Status::kOk
                                                                : FrameRecord::Status::kInvalidPose;
                    if (estimate.tracking_from_body)
                    {
                        const auto& pose = *estimate.tracking_from_body;
                        for (std::size_t i = 0; i < 3; ++i)
                            record.translation[i] = pose.translation_m[i];
                        for (std::size_t i = 0; i < 4; ++i)
                            record.quaternion_xyzw[i] = pose.orientation_xyzw[i];
                    }
                    record.track_duration_ms =
                        std::chrono::duration<double, std::milli>(track_end - track_start).count();
                    RecordFrame(record);
                }
                if (publish_features_ &&
                    (estimate.tracking_from_body || publish_frame_diagnostics_))
                {
                    observations = session_->GetFeatures(0);
                }
                if (publish_pose_inputs_)
                {
                    pose_input_observations = session_->GetPoseInputs(0);
                }
                last_image_timestamp_ns_ = timestamp_ns;
                const auto reset_start = std::chrono::steady_clock::now();
                if (use_imu_ && estimate.tracking_from_body)
                {
                    ResetPropagator(timestamp_ns, *estimate.tracking_from_body, frame_result);
                }
                const auto reset_end = std::chrono::steady_clock::now();
                const double track_ms =
                    std::chrono::duration<double, std::milli>(track_end - track_start).count();
                const double reset_ms =
                    std::chrono::duration<double, std::milli>(reset_end - reset_start).count();
                const double registration_ms =
                    std::chrono::duration<double, std::milli>(track_start - registration_start)
                        .count();
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                    "vio_timing frame=%u registered_imu=%zu register=%.2fms "
                    "localization_process=%.2fms external_reset=%.2fms ext_prop=%s",
                    left->frame_index, registered_imu.size(), registration_ms, track_ms, reset_ms,
                    enable_external_propagation_ ? "on" : "off");
            }
            const double elapsed_ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                    .count();
            if (publish_pose_inputs_)
            {
                PublishFeatures(pose_input_pub_, timestamp_ns, left->frame_index, left->width,
                    left->height, pose_input_observations, nullptr,
                    estimate.tracking_from_body.has_value(), true);
            }
            if (publish_frame_diagnostics_)
                PublishFeatures(feature_pub_, timestamp_ns, left->frame_index, left->width,
                    left->height, observations, &frame_diagnostics,
                    estimate.tracking_from_body.has_value());
            if (!estimate.tracking_from_body)
            {
                if (localization_history_)
                {
                    if (localized_)
                    {
                        localized_ = false;
                        localization_history_->Clear();
                        PublishSlamStatus("WAITING",
                            "tracking lost; requesting saved-map localization", timestamp_ns);
                    }
                    HandleSlamResult(frame, timestamp_ns, frame_result);
                    PublishLocalizationImage(frame);
                }
                const auto session_status = session_->GetStatus();
                const double imu_gap_ms = (session_status.last_imu_sample_timestamp_ns &&
                                                session_status.latest_image_timestamp_ns)
                    ? 1e-6 *
                        static_cast<double>(*session_status.last_imu_sample_timestamp_ns -
                            *session_status.latest_image_timestamp_ns)
                    : std::numeric_limits<double>::quiet_NaN();
                ++lost_frames_;
                ++lost_reasons_[LocalReasonLabel(session_status.local_reason)];
                if (lost_frames_ % 300 == 0)
                {
                    std::string summary;
                    for (const auto& entry : lost_reasons_)
                        summary += " " + entry.first + "=" + std::to_string(entry.second);
                    RCLCPP_INFO(get_logger(),
                        "VIO_LOST_STATS lost=%lu tracked=%lu reset_id=%lu world_epoch=%u "
                        "excitation_t=%.3fm excitation_r=%.3frad reasons:%s",
                        static_cast<unsigned long>(lost_frames_),
                        static_cast<unsigned long>(tracked_frames_),
                        static_cast<unsigned long>(session_status.local_reset_id),
                        session_status.world_epoch, session_status.excitation_translation_m,
                        session_status.excitation_rotation_rad, summary.c_str());
                }
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "spacemit_vslam returned invalid pose for frame=%u (%.2f ms) reason=%s "
                    "imu_gap=%.1fms",
                    left->frame_index, elapsed_ms, LocalReasonLabel(session_status.local_reason),
                    imu_gap_ms);
                return;
            }

            // Preserve a valid local pose even if the Session map update failed.
            // Saved-map failures and history copies must not skip this publication.
            PublishImagePose(estimate, left->frame_index);
            if (estimate.timestamp_ns == timestamp_ns)
                PublishLocalizationImage(frame);
            if (publish_features_ && !publish_frame_diagnostics_)
            {
                PublishFeatures(feature_pub_, estimate.timestamp_ns, left->frame_index, left->width,
                    left->height, observations, nullptr, true);
            }
            ++tracked_frames_;

            HandleSlamResult(frame, timestamp_ns, frame_result);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                "tracked=%" PRIu64 " frame=%u track=%.2fms", tracked_frames_, left->frame_index,
                elapsed_ms);
        }
        catch (const std::exception& error)
        {
            failure = error.what();
            PublishTrackingMode("ERROR");
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 2000, "VIO stereo callback failed: %s", error.what());
        }
    }

    void PublishTrackingMode(
        const char* mode, std::uint32_t frame = 0, std::int64_t timestamp_ns = 0)
    {
        // Called by serialized stereo work, or with exclusive session ownership
        // during enable/stop. No extra timer or tracker lock is required.
        std_msgs::msg::String message;
        message.data = mode;
        tracking_mode_pub_->publish(message);
        if (last_tracking_mode_ != mode)
        {
            RCLCPP_INFO(get_logger(), "tracking_mode=%s frame=%u timestamp_ns=%" PRId64, mode,
                frame, timestamp_ns);
            last_tracking_mode_ = mode;
        }
    }

    localization::InputImage MakeImage(const std::uint8_t* address, const Frame& message,
        std::int64_t timestamp_ns, std::uint32_t camera_index) const
    {
        localization::InputImage image;
        image.pixels = address;
        image.width = static_cast<std::int32_t>(message.width);
        image.height = static_cast<std::int32_t>(message.height);
        image.pitch = static_cast<std::int32_t>(
            message.plane_stride[0] == 0 ? message.width : message.plane_stride[0]);
        image.timestamp_ns = timestamp_ns;
        image.camera_index = camera_index;
        return image;
    }

    // --- 坐标系连续性：检测 local_reset_id 跳变并累积 SE3 变换 ---
    // Applies the origin remap to one raw local pose in place, so the visual
    // pose publication and the IMU propagator seed share one world frame.
    // Applying it twice to the same raw pose in one frame is idempotent.
    void RemapWorldPose(Eigen::Quaternionf& q, Eigen::Vector3f& t)
    {
        const auto status = session_->GetStatus();
        const std::uint64_t cur_reset_id = status.local_reset_id;
        if (!world_offset_ready_)
        {
            last_local_reset_id_ = cur_reset_id;
            world_offset_q_ = Eigen::Quaternionf::Identity();
            world_offset_t_ = Eigen::Vector3f::Zero();
            world_offset_ready_ = true;
        }
        else if (cur_reset_id != last_local_reset_id_)
        {
            // 坐标原点发生重置：令新偏移使轨迹连续
            // new_q = prev_global_q * raw_q^-1
            // new_t = prev_global_t - new_q * raw_t
            const Eigen::Quaternionf new_q = prev_global_q_ * q.conjugate();
            const Eigen::Vector3f new_t = prev_global_t_ - new_q * t;
            world_offset_q_ = new_q;
            world_offset_t_ = new_t;
            RCLCPP_WARN(get_logger(),
                "VIO local_reset_id %lu->%lu: pose origin remapped for trajectory continuity",
                static_cast<unsigned long>(last_local_reset_id_),
                static_cast<unsigned long>(cur_reset_id));
            last_local_reset_id_ = cur_reset_id;
        }
        const Eigen::Quaternionf global_q = world_offset_q_ * q;
        const Eigen::Vector3f global_t = world_offset_q_ * t + world_offset_t_;
        q = global_q;
        t = global_t;
        prev_global_q_ = global_q;
        prev_global_t_ = global_t;
    }

    void PublishImagePose(const localization::PoseEstimate& estimate, std::uint32_t frame_index)
    {
        nav_msgs::msg::Odometry message;
        message.header.stamp = rclcpp::Time(estimate.timestamp_ns);
        message.header.frame_id = world_frame_;
        message.child_frame_id = rig_frame_;
        FillPose(message, *estimate.tracking_from_body);

        // --- 坐标系连续性：检测 local_reset_id 跳变并累积 SE3 变换 ---
        {
            Eigen::Quaternionf raw_q(static_cast<float>(message.pose.pose.orientation.w),
                static_cast<float>(message.pose.pose.orientation.x),
                static_cast<float>(message.pose.pose.orientation.y),
                static_cast<float>(message.pose.pose.orientation.z));
            Eigen::Vector3f raw_t(static_cast<float>(message.pose.pose.position.x),
                static_cast<float>(message.pose.pose.position.y),
                static_cast<float>(message.pose.pose.position.z));
            RemapWorldPose(raw_q, raw_t);

            message.pose.pose.position.x = static_cast<double>(raw_t.x());
            message.pose.pose.position.y = static_cast<double>(raw_t.y());
            message.pose.pose.position.z = static_cast<double>(raw_t.z());
            message.pose.pose.orientation.x = static_cast<double>(raw_q.x());
            message.pose.pose.orientation.y = static_cast<double>(raw_q.y());
            message.pose.pose.orientation.z = static_cast<double>(raw_q.z());
            message.pose.pose.orientation.w = static_cast<double>(raw_q.w());
        }
        // ---------------------------------------------------------------

        if (estimate.uncertainty)
        {
            const auto& matrix = estimate.uncertainty->matrix;
            std::copy(matrix.begin(), matrix.end(), message.pose.covariance.begin());
        }
        else
        {
            message.pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Pose uncertainty unavailable; publishing unknown covariance as NaN");
        }
        image_pose_pub_->publish(message);
        PublishCameraTransform(message);
        geometry_msgs::msg::PoseStamped trajectory_pose;
        trajectory_pose.header = message.header;
        trajectory_pose.pose = message.pose.pose;
        trajectory_poses_.push_back(std::move(trajectory_pose));
        while (trajectory_poses_.size() > static_cast<std::size_t>(trajectory_max_length_))
        {
            trajectory_poses_.pop_front();
        }
        const auto now = std::chrono::steady_clock::now();
        if (!trajectory_published_ ||
            now - last_trajectory_publish_ >=
                std::chrono::milliseconds(trajectory_publish_period_ms_))
        {
            nav_msgs::msg::Path trajectory;
            trajectory.header = message.header;
            trajectory.poses.assign(trajectory_poses_.begin(), trajectory_poses_.end());
            trajectory_pub_->publish(trajectory);
            last_trajectory_publish_ = now;
            trajectory_published_ = true;
        }
        last_image_frame_index_ = frame_index;
        PublishVisualization(message);
    }

    void PublishLocalizationImage(const PendingStereo& frame)
    {
        const bool left_wanted =
            localization_image_pub_ && localization_image_pub_->get_subscription_count() > 0;
        const bool right_wanted = localization_right_image_pub_ &&
            localization_right_image_pub_->get_subscription_count() > 0;
        if (!left_wanted && !right_wanted)
            return;
        const auto now = std::chrono::steady_clock::now();
        if (now - last_localization_image_publish_ < localization_image_period_)
            return;
        last_localization_image_publish_ = now;
        try
        {
            if (left_wanted)
            {
                auto image = std::make_unique<sensor_msgs::msg::Image>();
                image->header = frame.left->header;
                image->height = frame.left->height;
                image->width = frame.left->width;
                image->encoding = sensor_msgs::image_encodings::MONO8;
                image->step = image->width;
                image->data = frame.left_buffer.CopyY(*frame.left);
                localization_image_pub_->publish(std::move(image));
            }
            if (right_wanted)
            {
                auto image = std::make_unique<sensor_msgs::msg::Image>();
                image->header = frame.right->header;
                image->height = frame.right->height;
                image->width = frame.right->width;
                image->encoding = sensor_msgs::image_encodings::MONO8;
                image->step = image->width;
                image->data = frame.right_buffer.CopyY(*frame.right);
                localization_right_image_pub_->publish(std::move(image));
            }
        }
        catch (const std::exception& error)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Localization image copy/publication failed: %s", error.what());
        }
    }

    void PublishCameraTransform(const nav_msgs::msg::Odometry& message)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header = message.header;
        transform.child_frame_id = rig_frame_;
        transform.transform.translation.x = message.pose.pose.position.x;
        transform.transform.translation.y = message.pose.pose.position.y;
        transform.transform.translation.z = message.pose.pose.position.z;
        transform.transform.rotation = message.pose.pose.orientation;
        tf_broadcaster_->sendTransform(transform);
    }

    void PublishVisualization(const nav_msgs::msg::Odometry& message)
    {
        const auto now = std::chrono::steady_clock::now();
        if (visualization_published_ &&
            now - last_visualization_publish_ <
                std::chrono::milliseconds(visualization_publish_period_ms_))
        {
            return;
        }

        visualization_msgs::msg::MarkerArray markers;
        visualization_msgs::msg::Marker trajectory;
        trajectory.header = message.header;
        trajectory.ns = "vio_trajectory";
        trajectory.id = 0;
        trajectory.type = visualization_msgs::msg::Marker::LINE_STRIP;
        trajectory.action = visualization_msgs::msg::Marker::ADD;
        trajectory.pose.orientation.w = 1.0;
        trajectory.scale.x = trajectory_line_width_;
        trajectory.color.r = 0.10F;
        trajectory.color.g = 0.85F;
        trajectory.color.b = 1.00F;
        trajectory.color.a = 1.00F;
        trajectory.points.reserve(trajectory_poses_.size());
        for (const auto& pose : trajectory_poses_)
        {
            geometry_msgs::msg::Point point;
            point.x = pose.pose.position.x;
            point.y = pose.pose.position.y;
            point.z = pose.pose.position.z;
            trajectory.points.push_back(point);
        }
        markers.markers.push_back(std::move(trajectory));

        const Eigen::Vector3f origin(static_cast<float>(message.pose.pose.position.x),
            static_cast<float>(message.pose.pose.position.y),
            static_cast<float>(message.pose.pose.position.z));
        const Eigen::Quaternionf world_from_rig(static_cast<float>(message.pose.pose.orientation.w),
            static_cast<float>(message.pose.pose.orientation.x),
            static_cast<float>(message.pose.pose.orientation.y),
            static_cast<float>(message.pose.pose.orientation.z));
        const std::array<Eigen::Vector3f, 3> axes{
            Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(), Eigen::Vector3f::UnitZ()};
        const std::array<std::array<float, 3>, 3> colors{{
            {{1.00F, 0.15F, 0.15F}},
            {{0.15F, 1.00F, 0.15F}},
            {{0.15F, 0.35F, 1.00F}},
        }};
        for (std::size_t index = 0; index < axes.size(); ++index)
        {
            visualization_msgs::msg::Marker axis;
            axis.header = message.header;
            axis.ns = "camera_rig_axes";
            axis.id = static_cast<std::int32_t>(index);
            axis.type = visualization_msgs::msg::Marker::ARROW;
            axis.action = visualization_msgs::msg::Marker::ADD;
            axis.scale.x = camera_axis_shaft_diameter_;
            axis.scale.y = camera_axis_shaft_diameter_ * 2.0;
            axis.scale.z = camera_axis_shaft_diameter_ * 3.0;
            axis.color.r = colors[index][0];
            axis.color.g = colors[index][1];
            axis.color.b = colors[index][2];
            axis.color.a = 1.0F;
            geometry_msgs::msg::Point start;
            start.x = origin.x();
            start.y = origin.y();
            start.z = origin.z();
            const Eigen::Vector3f end = origin + world_from_rig * axes[index] * camera_axis_length_;
            geometry_msgs::msg::Point finish;
            finish.x = end.x();
            finish.y = end.y();
            finish.z = end.z();
            axis.points = {start, finish};
            markers.markers.push_back(std::move(axis));
        }
        visualization_pub_->publish(markers);
        last_visualization_publish_ = now;
        visualization_published_ = true;
    }

    void PublishSlamPose(std::int64_t timestamp_ns, const localization::Pose& pose)
    {
        if (!slam_pose_pub_ || !slam_trajectory_pub_)
        {
            return;
        }
        nav_msgs::msg::Odometry message;
        message.header.stamp = rclcpp::Time(timestamp_ns);
        message.header.frame_id = localized_ ? slam_map_frame_ : slam_local_frame_;
        message.child_frame_id = rig_frame_;
        FillPose(message, pose);
        slam_pose_pub_->publish(message);

        geometry_msgs::msg::PoseStamped trajectory_pose;
        trajectory_pose.header = message.header;
        trajectory_pose.pose = message.pose.pose;
        slam_trajectory_poses_.push_back(std::move(trajectory_pose));
        while (slam_trajectory_poses_.size() > static_cast<std::size_t>(trajectory_max_length_))
        {
            slam_trajectory_poses_.pop_front();
        }
        PublishSlamTrajectory(message);
    }

    void PublishSlamTrajectory(const nav_msgs::msg::Odometry& message)
    {
        const auto now = std::chrono::steady_clock::now();
        if (slam_trajectory_published_ &&
            now - last_slam_trajectory_publish_ <
                std::chrono::milliseconds(trajectory_publish_period_ms_))
        {
            return;
        }
        nav_msgs::msg::Path trajectory;
        trajectory.header = message.header;
        trajectory.poses.assign(slam_trajectory_poses_.begin(), slam_trajectory_poses_.end());
        slam_trajectory_pub_->publish(trajectory);
        last_slam_trajectory_publish_ = now;
        slam_trajectory_published_ = true;
    }

    void UpdateMapMetrics(double submit_ms)
    {
        const auto diagnostics = session_->GetMapStats();
        for (const auto& event : session_->GetLoopClosures())
            loop_closure_timestamps_.insert(event.timestamp_ns);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "mapping submit=%.2fms correction_events=%zu diagnostic_metrics=%zu", submit_ms,
            loop_closure_timestamps_.size(), diagnostics.metrics.size());
    }

    void PublishFeatures(
        const rclcpp::Publisher<common::msg::FeaturePointArray>::SharedPtr& publisher,
        std::int64_t timestamp_ns, std::uint32_t frame_index, std::uint32_t image_width,
        std::uint32_t image_height,
        const std::vector<localization::FeatureObservation>& observations,
        const localization::FrameQuality* diagnostics = nullptr, bool pose_valid = false,
        bool pose_inputs_only = false)
    {
        if (!publisher)
            return;
        common::msg::FeaturePointArray message;
        message.header.stamp = rclcpp::Time(timestamp_ns);
        message.header.frame_id = "camera_left";
        message.source_frame_index = frame_index;
        message.image_width = image_width;
        message.image_height = image_height;
        if (diagnostics)
        {
            feature_diagnostics_.Populate(
                message, timestamp_ns, observations, *diagnostics, pose_valid);
            publisher->publish(message);
            return;
        }
        message.pose_valid = pose_valid;
        message.pose_inputs_available = pose_inputs_only;
        message.points.reserve(observations.size());
        for (const auto& observation : observations)
        {
            if (observation.sensor_id != 0 || !std::isfinite(observation.pixel[0]) ||
                !std::isfinite(observation.pixel[1]))
            {
                continue;
            }
            common::msg::FeaturePoint point;
            point.id = observation.track_id;
            point.x = observation.pixel[0];
            point.y = observation.pixel[1];
            point.pose_input = pose_inputs_only;
            point.track_observation_count = 1;
            message.points.push_back(point);
        }
        message.tracked_feature_count = static_cast<std::uint32_t>(message.points.size());
        message.pose_input_count = pose_inputs_only ? message.tracked_feature_count : 0;
        publisher->publish(message);
    }

    void PublishPropagatedPose(const PropagatedState& state)
    {
        nav_msgs::msg::Odometry message;
        message.header.stamp = rclcpp::Time(state.timestamp_ns);
        message.header.frame_id = world_frame_;
        message.child_frame_id = rig_frame_;
        message.pose.pose.position.x = state.position.x();
        message.pose.pose.position.y = state.position.y();
        message.pose.pose.position.z = state.position.z();
        message.pose.pose.orientation.x = state.world_from_rig.x();
        message.pose.pose.orientation.y = state.world_from_rig.y();
        message.pose.pose.orientation.z = state.world_from_rig.z();
        message.pose.pose.orientation.w = state.world_from_rig.w();
        const Eigen::Vector3f velocity_rig = state.world_from_rig.conjugate() * state.velocity;
        message.twist.twist.linear.x = velocity_rig.x();
        message.twist.twist.linear.y = velocity_rig.y();
        message.twist.twist.linear.z = velocity_rig.z();
        // Dead-reckoned between visual updates; uncertainty is not modelled.
        message.pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
        imu_pose_pub_->publish(message);
    }

    void FillPose(nav_msgs::msg::Odometry& message, const localization::Pose& pose) const
    {
        message.pose.pose.position.x = pose.translation_m[0];
        message.pose.pose.position.y = pose.translation_m[1];
        message.pose.pose.position.z = pose.translation_m[2];
        message.pose.pose.orientation.x = pose.orientation_xyzw[0];
        message.pose.pose.orientation.y = pose.orientation_xyzw[1];
        message.pose.pose.orientation.z = pose.orientation_xyzw[2];
        message.pose.pose.orientation.w = pose.orientation_xyzw[3];
    }

    void ResetPropagator(std::int64_t timestamp_ns, const localization::Pose& pose,
        const localization::TrackingResult& result)
    {
        const auto& imu_state = result.imu;
        const auto& gravity = result.gravity;
        Eigen::Quaternionf world_from_rig = QuaternionFromPose(pose);
        Eigen::Vector3f position = VectorFromPose(pose);
        // Seed in the same origin-remapped world frame that /vio/pose/image
        // publishes, so a local_reset_id jump cannot separate the two topics.
        RemapWorldPose(world_from_rig, position);
        const auto rig_from_imu = RigFromImuRotation();

        Eigen::Vector3f gravity_rig;
        Eigen::Vector3f velocity = Eigen::Vector3f::Zero();
        Eigen::Vector3f gyro_bias = Eigen::Vector3f::Zero();
        Eigen::Vector3f accel_bias = Eigen::Vector3f::Zero();
        bool gravity_publish_ready = false;
        if (imu_state && gravity)
        {
            gravity_rig = Eigen::Vector3f((*gravity)[0], (*gravity)[1], (*gravity)[2]);
            velocity = Eigen::Vector3f(imu_state->velocity_tracking_m_s[0],
                imu_state->velocity_tracking_m_s[1], imu_state->velocity_tracking_m_s[2]);
            gyro_bias = Eigen::Vector3f(imu_state->estimated_bias.angular_rad_s[0],
                imu_state->estimated_bias.angular_rad_s[1],
                imu_state->estimated_bias.angular_rad_s[2]);
            accel_bias = Eigen::Vector3f(imu_state->estimated_bias.linear_m_s2[0],
                imu_state->estimated_bias.linear_m_s2[1], imu_state->estimated_bias.linear_m_s2[2]);
            gravity_publish_ready = true;
        }
        else
        {
            // spacemit_vslam exposes gravity/bias only after inertial
            // initialization.  Do not leave the required high-rate pose
            // topic silent during that interval: use the newest camera IMU
            // sample to establish a gravity direction, then replace this
            // seed with the tracker state as soon as it becomes available.
            std::optional<ImuSample> latest;
            {
                std::lock_guard<std::mutex> lock(imu_mutex_);
                for (auto it = imu_history_.rbegin(); it != imu_history_.rend(); ++it)
                {
                    if (it->timestamp_ns <= timestamp_ns)
                    {
                        latest = *it;
                        break;
                    }
                }
            }
            if (!latest)
                return;
            Eigen::Vector3f acceleration = latest->acceleration;
            {
                std::lock_guard<std::mutex> lock(imu_mutex_);
                if (static_gravity_ready_)
                {
                    acceleration = static_acceleration_;
                    gravity_publish_ready = true;
                }
            }
            const Eigen::Vector3f accel_rig = rig_from_imu * acceleration;
            const float magnitude = accel_rig.norm();
            if (!(magnitude > 1.0e-3F) || !std::isfinite(magnitude))
            {
                return;
            }
            gravity_rig = -accel_rig * (kGravityMps2 / magnitude);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                "propagator seeded from raw IMU while spacemit_vslam "
                "inertial state initializes");
        }
        const Eigen::Vector3f gravity_world = world_from_rig * gravity_rig;
        if (gravity_publish_ready)
        {
            geometry_msgs::msg::Vector3Stamped message;
            message.header.stamp = rclcpp::Time(timestamp_ns);
            message.header.frame_id = world_frame_;
            message.vector.x = gravity_world.x();
            message.vector.y = gravity_world.y();
            message.vector.z = gravity_world.z();
            gravity_pub_->publish(message);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                "gravity world=[%.5f %.5f %.5f] norm=%.5f source=%s", gravity_world.x(),
                gravity_world.y(), gravity_world.z(), gravity_world.norm(),
                (imu_state && gravity) ? "spacemit_vslam" : "static_imu");
        }

        if (!enable_external_propagation_)
        {
            return;
        }

        std::lock_guard<std::mutex> propagation_lock(propagation_mutex_);
        std::deque<ImuSample> imu_history;
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            imu_history = imu_history_;
        }

        propagator_.Reset(timestamp_ns, world_from_rig, position, velocity, gravity_world,
            gyro_bias, accel_bias, rig_from_imu);
        for (const auto& sample : imu_history)
        {
            if (sample.timestamp_ns > timestamp_ns)
            {
                propagator_.Integrate(sample);
            }
        }
        propagation_reset_ns_.store(timestamp_ns, std::memory_order_relaxed);
    }

    Eigen::Matrix3f RigFromImuRotation() const
    {
        // spacemit_vslam owns the parsed rig. The Kalibr convention uses the
        // left camera as the rig frame, so the extrinsic is cached at startup.
        return rig_from_imu_;
    }

    message_filters::Subscriber<Frame> left_sub_;
    message_filters::Subscriber<Frame> right_sub_;
    std::unique_ptr<message_filters::Synchronizer<StereoSyncPolicy>> sync_;
    std::vector<ReplayKey> replay_keys_;
    std::size_t replay_position_ = 0;
    bool replay_failed_ = false;
    bool replay_paused_ = false;
    bool replay_record_failed_ = false;
    std::atomic<bool> replay_imu_overflow_{false};
    bool replay_pair_pending_ = false;
    Frame::ConstSharedPtr replay_left_, replay_right_;
    rclcpp::Subscription<Frame>::SharedPtr replay_left_sub_, replay_right_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr replay_pause_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr replay_ack_pub_, replay_ready_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr replay_imu_ack_pub_;
    rclcpp::TimerBase::SharedPtr replay_watchdog_;
    std::chrono::steady_clock::time_point replay_deadline_;
    std::chrono::steady_clock::duration replay_timeout_{};
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::CallbackGroup::SharedPtr stereo_callback_group_;
    rclcpp::CallbackGroup::SharedPtr ingress_group_;
    rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr image_pose_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr localization_image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr localization_right_image_pub_;
    std::chrono::milliseconds localization_image_period_{};
    std::chrono::steady_clock::time_point last_localization_image_publish_{};
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tracking_mode_pub_;
    std::string last_tracking_mode_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr imu_pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr gravity_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr slam_pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr slam_trajectory_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr slam_status_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr slam_ready_pub_;
    rclcpp::node_interfaces::NodeGraphInterface::SharedPtr slam_graph_;
    rclcpp::Event::SharedPtr slam_graph_event_;
    std::shared_ptr<ExecutorEvent> slam_readiness_event_;
    std::atomic<bool> slam_graph_stop_{false};
    std::thread slam_graph_thread_;
    bool slam_ready_value_{false};
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr global_hint_sub_;
    rclcpp::CallbackGroup::SharedPtr aliked_feature_callback_group_;
    rclcpp::Subscription<common::msg::AlikedQuery>::SharedPtr aliked_feature_sub_;
    std::mutex aliked_feature_mutex_;
    std::condition_variable aliked_feature_condition_;
    std::map<std::int64_t, common::msg::AlikedQuery::ConstSharedPtr> aliked_features_;
    std::string aliked_query_topic_;
    std::size_t aliked_query_min_features_{kAlikedQueryMinFeatures};
    std::size_t aliked_query_max_features_{kAlikedQueryMaxFeatures};
    std::int64_t aliked_query_wait_ms_{kAlikedQueryWaitMs};
    double aliked_query_cache_seconds_{kAlikedQueryCacheSeconds};
    std::size_t aliked_query_cache_size_{kAlikedQueryCacheSize};
    std::atomic<std::uint64_t> optional_work_failures_{0};
    std::shared_ptr<ExecutorEvent> localization_event_;
    std::shared_ptr<LocalizationRequest> localization_request_ =
        std::make_shared<LocalizationRequest>();
    std::unique_ptr<LocalizationHistory> localization_history_;
    localization::SearchRegion localization_settings_{};
    std::int64_t localization_max_age_ns_{};
    bool external_alignment_{false};
    bool recovery_attempted_{false};
    Eigen::Isometry3d map_from_odom_ = Eigen::Isometry3d::Identity();
    bool localized_{false};
    bool publish_map_to_odom_tf_{false};
    bool slam_save_attempted_{false};
    double slam_save_timeout_sec_{60};
    std::ofstream localization_audit_;
    std::string slam_map_save_directory_, slam_map_load_directory_;
    localization::MapOutput map_output_ = localization::MapOutput::kSnapshot;
    std::string slam_local_frame_, slam_map_frame_;
    rclcpp::Publisher<common::msg::FeaturePointArray>::SharedPtr feature_pub_;
    rclcpp::Publisher<common::msg::FeaturePointArray>::SharedPtr pose_input_pub_;
    FrameFeatureDiagnostics feature_diagnostics_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr visualization_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::deque<geometry_msgs::msg::PoseStamped> trajectory_poses_;
    std::deque<geometry_msgs::msg::PoseStamped> slam_trajectory_poses_;
    std::unique_ptr<localization::Session> session_;
    float minimum_observation_depth_m_ = 0.0F;
    std::shared_mutex session_mutex_;
    std::atomic<bool> enabled_{false};
    std::int64_t session_start_ns_{0};
    localization::RigCalibration rig_config_;
    localization::Options session_options_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_;
    std::mutex odometry_mutex_;

    std::string world_frame_;
    std::string rig_frame_;
    std::unique_ptr<FrameRecorder> frame_recorder_;
    std::unique_ptr<FrameRecorder> slam_frame_recorder_;
    std::string image_pose_topic_;
    std::string imu_pose_topic_;
    std::string gravity_topic_;
    std::string trajectory_topic_;
    std::string feature_topic_;
    std::string pose_input_topic_;
    std::string slam_pose_topic_;
    std::string slam_trajectory_topic_;
    bool use_imu_ = true;
    camera_sdk::KalibrTimeAlignment imu_time_alignment_;
    bool enable_external_propagation_ = false;
    bool publish_static_gravity_fallback_ = true;
    bool publish_features_ = true;
    bool publish_frame_diagnostics_ = false;
    bool publish_pose_inputs_ = false;
    bool slam_enabled_ = false;
    int trajectory_max_length_{2000};
    int trajectory_publish_period_ms_{100};
    int visualization_publish_period_ms_{50};
    double trajectory_line_width_{0.012};
    double camera_axis_length_{0.15};
    double camera_axis_shaft_diameter_{0.012};
    bool trajectory_published_{false};
    bool slam_trajectory_published_{false};
    std::chrono::steady_clock::time_point last_trajectory_publish_{};
    std::chrono::steady_clock::time_point last_slam_trajectory_publish_{};
    std::chrono::steady_clock::time_point last_visualization_publish_{};
    bool visualization_published_{false};
    std::set<std::int64_t> loop_closure_timestamps_;
    Eigen::Matrix3f rig_from_imu_ = Eigen::Matrix3f::Identity();
    int gravity_static_min_samples_{120};
    double gravity_accel_tolerance_m_s2_{0.75};
    double gravity_gyro_threshold_rad_s_{0.08};
    int expected_image_width_{0};
    int expected_image_height_{0};

    std::mutex imu_mutex_;
    std::mutex stereo_pending_mutex_;
    using BridgeQueue = ::vio::RotationBridgeQueue<PendingStereo>;
    // Startup-only: changing queue ownership while callbacks run is unsafe.
    const bool rotation_bridge_enabled_{declare_parameter<bool>("rotation_bridge_enabled", true)};
    BridgeQueue::MotionHistory rotation_history_;  // Protected by imu_mutex_.

    // Keep the lifecycle calls on pending_stereo_ responsible for BOTH
    // owners. VO, strict replay and bridge-disabled runs retain the original slot.
    struct StereoSlots
    {
        std::unique_ptr<PendingStereo> single;
        BridgeQueue adaptive{true};

        explicit operator bool() const noexcept { return single || adaptive.IsReady(); }

        void Reset() noexcept
        {
            single.reset();
            adaptive.Reset();
        }

        void Swap(std::unique_ptr<PendingStereo>& frame) noexcept { single.swap(frame); }

        const PendingStereo* operator->() const noexcept { return single.get(); }

        operator std::unique_ptr<PendingStereo>() && noexcept { return std::move(single); }
    } pending_stereo_;

    std::shared_ptr<ExecutorEvent> tracking_event_;
    std::deque<ImuSample> imu_history_;
    std::deque<ImuSample> pending_imu_;
    Eigen::Vector3f static_acceleration_sum_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f static_acceleration_ = Eigen::Vector3f::Zero();
    int static_gravity_samples_{0};
    bool static_gravity_ready_{false};
    std::int64_t last_imu_timestamp_ = 0;
    std::int64_t last_registered_imu_timestamp_ = 0;
    std::int64_t last_image_timestamp_ns_ = 0;
    std::mutex propagation_mutex_;
    ImuPropagator propagator_;
    std::uint64_t tracked_frames_ = 0;
    std::int64_t gravity_reference_ns_{0};
    std::array<float, 3> gravity_reference_rig_{};
    std::uint64_t lost_frames_ = 0;
    std::map<std::string, std::uint64_t> lost_reasons_;
    std::uint64_t imu_samples_ = 0;
    std::atomic<std::int64_t> propagation_reset_ns_{0};
    double propagation_max_age_ms_ = 200.0;
    std::uint64_t propagated_stale_samples_ = 0;
    std::uint64_t propagated_samples_ = 0;
    std::uint32_t last_image_frame_index_ = 0;
    // --- 坐标系连续性：防止 LOST->VIO 重置时位姿原点跳变 ---
    std::uint64_t last_local_reset_id_{0};
    bool world_offset_ready_{false};
    Eigen::Quaternionf world_offset_q_{Eigen::Quaternionf::Identity()};
    Eigen::Vector3f world_offset_t_{Eigen::Vector3f::Zero()};
    Eigen::Quaternionf prev_global_q_{Eigen::Quaternionf::Identity()};
    Eigen::Vector3f prev_global_t_{Eigen::Vector3f::Zero()};
    // ---------------------------------------------------------
    bool sys_initialized_{false};
    bool vb_initialized_{false};
    std::shared_ptr<DmaImportAudit> dma_import_audit_ = std::make_shared<DmaImportAudit>();
    std::unique_ptr<std::FILE, DmaAuditFileCloser> dma_audit_file_;
};

}  // namespace vio

RCLCPP_COMPONENTS_REGISTER_NODE(vio::RobotVioNode)
