/**
 * @file navigation_global_route.cpp
 * @brief Coordinate saved-map navigation using the existing PCT TomogramPlanner.
 */
// SPDX-License-Identifier: GPL-2.0-or-later
// 2026-12-21: SpacemiT restored UAV goal arbitration and progress reporting in C++.
#include <pybind11/embed.h>
#include <pybind11/stl.h>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/parameter_map.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace
{

namespace py = pybind11;
using Clock = std::chrono::steady_clock;
using Goal = geometry_msgs::msg::PoseStamped;
using Alignment = geometry_msgs::msg::TransformStamped;
using Odometry = nav_msgs::msg::Odometry;
using Path = nav_msgs::msg::Path;
using Text = std_msgs::msg::String;
using Json = nlohmann::json;
using Point = std::array<double, 3>;
using Parameters = std::map<std::string, rclcpp::Parameter>;

constexpr int64_t kNanoseconds = 1000000000;
constexpr double kProjectionWindow = 1.5;
constexpr double kEpsilon = 1e-9;

int64_t GetStamp(const std_msgs::msg::Header& header)
{
    if (header.stamp.sec < 0 || header.stamp.nanosec >= kNanoseconds)
        return -1;
    return header.stamp.sec * kNanoseconds + header.stamp.nanosec;
}

bool IsFinite(const Point& point)
{
    return std::all_of(point.begin(), point.end(),
        [](double value) { return std::isfinite(value); });
}

bool IsValid(const Eigen::Quaterniond& rotation)
{
    const double norm = rotation.norm();
    return std::isfinite(norm) && norm >= 1e-12;
}

Eigen::Quaterniond GetRotation(const geometry_msgs::msg::Quaternion& rotation)
{
    return {rotation.w, rotation.x, rotation.y, rotation.z};
}

// The SDK's site YAML uses pct_global_planner. UAV files already use this node's name
// and are handled by rclcpp. Never let a site file redirect the SCAN command stream.
Parameters ReadSiteDefaults(int argc, char** argv)
{
    Parameters defaults;
    for (int i = 1; i + 1 < argc; ++i)
    {
        if (std::string(argv[i]) != "--params-file")
            continue;
        const auto file = rclcpp::parameter_map_from_yaml_file(argv[++i]);
        const auto entry = file.find("/pct_global_planner");
        if (entry != file.end())
        {
            for (const auto& parameter : entry->second)
                defaults.insert_or_assign(parameter.get_name(), parameter);
        }
    }
    return defaults;
}

void PublishJson(const rclcpp::Publisher<Text>::SharedPtr& publisher, const Json& payload)
{
    Text message;
    message.data = payload.dump(-1, ' ', false, Json::error_handler_t::replace);
    publisher->publish(message);
}

struct Request
{
    uint64_t id;
    Point start;
    Point goal;
    Clock::time_point started;
};

struct Result
{
    Request request;
    std::vector<Point> points;
    Json metrics;
    std::string error;
};

/// The worker is the only owner of the PCT object. ROS callbacks never acquire the GIL.
class GlobalRoute final : public rclcpp::Node
{
public:
    explicit GlobalRoute(const Parameters& site)
        : Node("navigation_global_route")
    {
        const auto topic = [this](const std::string& key, const std::string& fallback)
        {
            return declare_parameter<std::string>(key, fallback);
        };
        map_frame_ = topic("map_frame", "map");
        odom_frame_ = topic("odom_frame", "odom");
        file_ = topic("tomogram_file", "");
        const auto default_frame = site.empty() ? "map_ros_gravity" : "map";
        file_frame_ = topic("tomogram_frame",
            GetSiteValue<std::string>(site, "tomogram_frame", default_frame));
        body_height_ = declare_parameter("body_height", 0.4);
        timeout_ = declare_parameter("odom_timeout_sec",
            GetSiteValue(site, "odom_timeout_sec", GetSiteValue(site, "odom_timeout", 1.0)));
        max_age_ = declare_parameter("goal_max_age_sec",
            GetSiteValue(site, "goal_max_age_sec", 5.0));
        future_ = declare_parameter("goal_future_tolerance_sec",
            GetSiteValue(site, "goal_future_tolerance_sec", 0.25));
        tolerance_ = declare_parameter("goal_tolerance_m",
            GetSiteValue(site, "goal_tolerance_m", 0.15));
        if (map_frame_.empty() || odom_frame_.empty() || map_frame_ == odom_frame_ ||
            !std::isfinite(body_height_) || body_height_ < 0 ||
            !std::isfinite(timeout_) || timeout_ <= 0 ||
            !std::isfinite(max_age_) || max_age_ <= 0 ||
            !std::isfinite(future_) || future_ < 0 || !std::isfinite(tolerance_) || tolerance_ <= 0)
            throw std::invalid_argument("Invalid frames, body height, timeout or goal tolerance");

        ReadPlannerOptions(site);
        auto retained = rclcpp::QoS(1).reliable().transient_local();
        path_pub_ = create_publisher<Path>(
            topic("output_path_topic", "/navigation/initial_path"), retained);
        visual_pub_ = create_publisher<Path>(
            topic("visualization_path_topic", "/navigation/global_path"), retained);
        task_pub_ = create_publisher<Text>(
            topic("status_topic", "/navigation/global_route_status"), retained);
        // Existing SDK diagnostics remain separate from the UAV task state and body route.
        pct_status_ = create_publisher<Text>(
            GetSiteValue<std::string>(site, "status_topic", "/pct/status"), retained);
        pct_path_ = create_publisher<Path>(
            GetSiteValue<std::string>(site, "visualization_path_topic", "/pct/path"), retained);
        goal_sub_ = create_subscription<Goal>(topic("input_goal_topic", "/move_base_simple/goal"),
            rclcpp::QoS(1).reliable(), [this](Goal::ConstSharedPtr goal) { AcceptGoal(*goal); });
        body_sub_ = create_subscription<Odometry>(topic("body_pose_topic", "/planning/body_odom"),
            rclcpp::SensorDataQoS(), [this](Odometry::ConstSharedPtr pose) { AcceptBody(*pose); });
        alignment_sub_ = create_subscription<Alignment>(
            topic("alignment_topic", "/navigation/map_to_odom"), retained,
            [this](Alignment::ConstSharedPtr transform) { AcceptAlignment(*transform); });
        result_timer_ = create_wall_timer(
            std::chrono::milliseconds(10), [this] { FinishSearch(); });
        result_timer_->cancel();
        Path empty;
        empty.header.frame_id = map_frame_;
        empty.header.stamp = now();
        visual_pub_->publish(empty);
        ReportTask("idle", "Awaiting explicit goal for PCT global planning");
        worker_ = std::thread(&GlobalRoute::RunSearchWorker, this);
    }

    ~GlobalRoute() override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closing_ = true;
        }
        changed_.notify_one();
        worker_.join();
    }

    /// Same internal operation as GlobalRoute.invalidate. No external cancellation transport.
    void Invalidate(const std::string& detail)
    {
        const bool active = state_ == "planning" || state_ == "global";
        ReplaceRequest(active);
        if (active)
            ReportTask("cancelled", detail);
    }

private:
    template<typename T>
    static T GetSiteValue(const Parameters& site, const std::string& key, const T& fallback)
    {
        const auto entry = site.find(key);
        return entry == site.end() ? fallback : entry->second.get_value<T>();
    }

    void ReadPlannerOptions(const Parameters& site)
    {
        const bool uav = site.empty();
        const auto flag = [this, &site](const std::string& key, bool fallback)
        {
            return declare_parameter(key, GetSiteValue(site, key, fallback));
        };
        for (const auto& option : std::map<std::string, bool>{
            {"binary_traversability", uav}, {"smooth_path", uav},
            {"surface_adjacency", uav}, {"clearance_enabled", !uav}})
            flags_[option.first] = flag(option.first, option.second);
        for (const auto& option : std::map<std::string, double>{
            {"obstacle_cost", 50.0}, {"obstacle_inflation_radius_m", 0.0},
            {"obstacle_inflation_cost", 20.0}, {"obstacle_inflation_decay_length_m", 0.0},
            {"cost_threshold", 20.0}, {"step_cost_weight", uav ? 0.0 : 1.0},
            {"max_step_height", uav ? 0.22 : 0.3}, {"preferred_clearance", 0.5},
            {"clearance_cost", 20.0}, {"snap_radius", 0.6},
            {"snap_height_tolerance", uav ? 0.3 : 1.0}})
        {
            const auto& name = option.first;
            costs_[name] = declare_parameter(name, GetSiteValue(site, name, option.second));
        }
        current_height_ = flag("goal_use_current_height", uav);
        body_goal_ = flag("goal_is_body_height", false);
        map_height_ = flag("goal_use_map_height",
            !uav && flags_.at("surface_adjacency") && !current_height_ && !body_goal_);
    }

    py::object LoadPlanner() const
    {
        auto module = py::module_::import("pct_global_planner.tomogram");
        py::dict options;
        options["frame_id"] = file_frame_;
        for (const auto& item : flags_)
            options[py::str(item.first)] = item.second;
        for (const auto& item : costs_)
            options[py::str(item.first)] = item.second;
        return module.attr("TomogramPlanner")(file_, **options);
    }

    /// Call exactly the same PCT library as UAV. No duplicate NPZ parsing or A* implementation.
    Result PlanRoute(const Request& request, const py::object& planner) const
    {
        auto route = planner.attr("plan")(request.start, request.goal,
            py::arg("goal_from_map") = map_height_);
        Result result{request, route.attr("points").cast<std::vector<Point>>(), {}, {}};
        if (result.points.size() < 2 ||
            !std::all_of(result.points.begin(), result.points.end(), IsFinite))
            throw std::runtime_error("Invalid PCT route");
        const auto length = route.attr("length").cast<double>();
        result.metrics = {{"route_poses", result.points.size()},
            {"native_path_points", result.points.size()},
            {"route_length", length}, {"native_path_length", length},
            {"layers", route.attr("layers").cast<std::vector<int>>()},
            {"height_gain", route.attr("height_gain").cast<double>()},
            {"snapped_start", route.attr("snapped_start").cast<Point>()},
            {"snapped_goal", route.attr("snapped_goal").cast<Point>()}};
        return result;
    }

    void RunSearchWorker()
    {
        py::gil_scoped_acquire acquire;
        py::object planner;
        std::string map_error;
        Json startup{{"request_id", 0}, {"frame_id", map_frame_}};
        try
        {
            planner = LoadPlanner();
            startup.update({{"state", "ready"}, {"detail", "PCT native multilayer map loaded"},
                {"map_layers", planner.attr("n_layers").cast<int>()}});
        }
        catch (const py::error_already_set& error)
        {
            map_error = py::str(error.value());
        }
        catch (const std::exception& error)
        {
            map_error = error.what();
        }

        // Native search owns mutable A* state. Keep one running and one replaceable request.
        std::unique_lock<std::mutex> lock(mutex_);
        // A goal may already be planning while the tomogram is loading.
        if (!closing_ && request_id_ == 0 && rclcpp::ok())
        {
            if (!map_error.empty())
                startup.update({{"state", "failed"}, {"detail", map_error}});
            PublishJson(pct_status_, startup);
        }
        while (true)
        {
            {
                py::gil_scoped_release release;
                changed_.wait(lock, [this] { return closing_ || pending_.has_value(); });
            }
            if (closing_)
                return;
            const auto request = *pending_;
            pending_.reset();
            lock.unlock();
            Result result{request, {}, {}, map_error};
            if (map_error.empty())
            {
                try
                {
                    result = PlanRoute(request, planner);
                }
                catch (const py::error_already_set& error)
                {
                    result.error = py::str(error.value());
                }
                catch (const std::exception& error)
                {
                    result.error = error.what();
                }
            }
            lock.lock();
            if (!closing_ && request.id == request_id_)
                result_ = std::move(result);
        }
    }

    void ReportTask(const std::string& state, const std::string& detail,
        Json fields = Json::object())
    {
        state_ = state;
        fields.update({{"state", state}, {"detail", detail}, {"request_id", request_id_}});
        PublishJson(task_pub_, fields);
    }

    void ReportPct(const std::string& state, const std::string& detail,
        Json fields = Json::object())
    {
        fields.update(metadata_);
        fields.update({{"state", state}, {"detail", detail},
            {"request_id", request_id_}, {"frame_id", map_frame_}});
        PublishJson(pct_status_, fields);
    }

    void PublishPaths(const std::vector<Point>& points)
    {
        // Equal clock samples must not cause SCAN to discard a replacement or an empty path.
        last_stamp_ = std::max(last_stamp_ + 1, now().nanoseconds());
        Path path;
        path.header.frame_id = map_frame_;
        path.header.stamp = rclcpp::Time(last_stamp_);
        path.poses.resize(points.size());
        for (size_t i = 0; i < points.size(); ++i)
        {
            auto& pose = path.poses[i];
            pose.header = path.header;
            pose.pose.position.x = points[i][0];
            pose.pose.position.y = points[i][1];
            pose.pose.position.z = points[i][2];
            const auto& before = points[i == 0 ? 0 : i - 1];
            const auto& after = points[std::min(i + 1, points.size() - 1)];
            const double yaw = std::atan2(after[1] - before[1], after[0] - before[0]);
            pose.pose.orientation.z = std::sin(yaw / 2);
            pose.pose.orientation.w = std::cos(yaw / 2);
        }
        pct_path_->publish(path);
        for (auto& pose : path.poses)
            pose.pose.position.z += body_height_;
        path_pub_->publish(path);
        visual_pub_->publish(path);
    }

    void ReplaceRequest(bool clear_paths)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++request_id_;
            pending_.reset();
            result_.reset();
        }
        result_timer_->cancel();
        route_.clear();
        arc_.clear();
        progress_ = 0.0;
        if (clear_paths)
            PublishPaths({});
    }

    void AcceptAlignment(const Alignment& message)
    {
        const auto& offset = message.transform.translation;
        const Eigen::Vector3d translation(offset.x, offset.y, offset.z);
        const auto rotation = GetRotation(message.transform.rotation);
        const int64_t stamp = GetStamp(message.header);
        if (message.header.frame_id != map_frame_ || message.child_frame_id != odom_frame_ ||
            stamp <= 0 || stamp == alignment_stamp_ ||
            !translation.allFinite() || !IsValid(rotation))
            return;
        alignment_stamp_ = stamp;
        alignment_ = Eigen::Translation3d(translation) * rotation.normalized();
    }

    Point TransformToMap(const Point& point) const
    {
        const Eigen::Vector3d mapped = *alignment_ * Eigen::Vector3d(point[0], point[1], point[2]);
        return {mapped.x(), mapped.y(), mapped.z()};
    }

    void AcceptBody(const Odometry& message)
    {
        const auto& position = message.pose.pose.position;
        body_ = Point{position.x, position.y, position.z};
        if (message.header.frame_id != odom_frame_ || !IsFinite(*body_))
        {
            body_.reset();
            return;
        }
        body_receipt_ = Clock::now();
        if (state_ != "global" || !alignment_)
            return;
        const auto mapped = TransformToMap(*body_);
        const Eigen::Vector3d measured(mapped[0], mapped[1], mapped[2]);
        AdvanceProgress(measured);
        if (arc_.back() - progress_ <= tolerance_ &&
            (measured - route_.back()).norm() <= tolerance_)
            ReportTask("completed", "Global route endpoint reached");
    }

    /// Project only onto the next 1.5 m. An endpoint near a loop's start is not an arrival.
    void AdvanceProgress(const Eigen::Vector3d& position)
    {
        const double upper = std::min(progress_ + kProjectionWindow, arc_.back());
        double nearest = std::numeric_limits<double>::infinity();
        double projected = progress_;
        const auto next = std::upper_bound(arc_.begin(), arc_.end(), progress_);
        for (size_t i = next - arc_.begin(); i < arc_.size() && arc_[i - 1] <= upper; ++i)
        {
            const double length = arc_[i] - arc_[i - 1];
            if (length <= kEpsilon)
                continue;
            const auto& start = route_[i - 1];
            const Eigen::Vector3d direction = (route_[i] - start) / length;
            const double along = std::clamp(arc_[i - 1] + (position - start).dot(direction),
                std::max(progress_, arc_[i - 1]), std::min(upper, arc_[i]));
            const auto sample = start + direction * (along - arc_[i - 1]);
            const double distance = (position - sample).norm();
            if (distance < nearest - kEpsilon)
            {
                nearest = distance;
                projected = along;
            }
        }
        progress_ = projected;
    }

    bool IsValidGoal(const Goal& message, const Point& requested) const
    {
        const int64_t stamp = GetStamp(message.header);
        if (stamp < 0 || !alignment_ || !IsFinite(requested) ||
            !IsValid(GetRotation(message.pose.orientation)) ||
            (message.header.frame_id != map_frame_ && message.header.frame_id != odom_frame_))
            return false;
        if (stamp == 0)
            return true;
        const double age = static_cast<double>(now().nanoseconds() - stamp) / kNanoseconds;
        return age <= max_age_ && age >= -future_;
    }

    void AcceptGoal(const Goal& message)
    {
        const auto& position = message.pose.position;
        const Point requested{position.x, position.y, position.z};
        if (!IsValidGoal(message, requested))
        {
            RCLCPP_WARN(get_logger(), "Rejected goal: check stamp, frame, pose and map alignment");
            return;
        }
        auto goal = message.header.frame_id == odom_frame_ ? TransformToMap(requested) : requested;
        ReplaceRequest(true);
        metadata_ = {{"goal_stamp_sec", message.header.stamp.sec},
            {"goal_stamp_nanosec", message.header.stamp.nanosec},
            {"requested_goal_frame", message.header.frame_id}, {"requested_goal", requested}};
        const auto started = Clock::now();
        if (!body_ || std::chrono::duration<double>(started - body_receipt_).count() > timeout_)
        {
            const std::string detail = "No fresh body odometry for global search";
            ReportTask("failed", detail);
            ReportPct("failed", detail);
            return;
        }

        // Snapshot both endpoints with the same transform. Later corrections change only
        // the measured progress and SCAN's odom projection of the fixed map reference.
        auto start = TransformToMap(*body_);
        start[2] -= body_height_;
        if (current_height_)
            goal[2] = start[2];
        else if (body_goal_)
            goal[2] -= body_height_;
        ReportTask("planning", "PCT native multilayer search");
        ReportPct("planning", "PCT native multilayer search");
        {
            std::lock_guard<std::mutex> lock(mutex_);
            pending_ = Request{request_id_, start, goal, started};
        }
        changed_.notify_one();
        result_timer_->reset();
    }

    void FinishSearch()
    {
        std::optional<Result> result;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            result = std::exchange(result_, std::nullopt);
        }
        if (!result || state_ != "planning" || result->request.id != request_id_)
            return;
        result_timer_->cancel();
        if (!result->error.empty())
        {
            ReportTask("failed", "PCT unavailable: " + result->error);
            ReportPct("failed", result->error);
            return;
        }
        for (const auto& point : result->points)
        {
            Eigen::Vector3d body(point[0], point[1], point[2] + body_height_);
            arc_.push_back(route_.empty() ? 0.0 : arc_.back() + (body - route_.back()).norm());
            route_.push_back(body);
        }
        PublishPaths(result->points);
        const auto elapsed = Clock::now() - result->request.started;
        const double elapsed_ms = std::chrono::duration<double, std::milli>(elapsed).count();
        ReportTask("global", "PCT route accepted",
            {{"route_poses", route_.size()}, {"elapsed_ms", elapsed_ms}});
        result->metrics["elapsed_ms"] = elapsed_ms;
        ReportPct("success", "PCT route published", std::move(result->metrics));
    }

    std::string map_frame_, odom_frame_, file_, file_frame_;
    double body_height_, timeout_, max_age_, future_, tolerance_;
    bool current_height_, body_goal_, map_height_;
    std::map<std::string, bool> flags_;
    std::map<std::string, double> costs_;
    rclcpp::Publisher<Path>::SharedPtr path_pub_, visual_pub_, pct_path_;
    rclcpp::Publisher<Text>::SharedPtr task_pub_, pct_status_;
    rclcpp::Subscription<Goal>::SharedPtr goal_sub_;
    rclcpp::Subscription<Odometry>::SharedPtr body_sub_;
    rclcpp::Subscription<Alignment>::SharedPtr alignment_sub_;
    rclcpp::TimerBase::SharedPtr result_timer_;
    std::optional<Eigen::Isometry3d> alignment_;
    std::optional<Point> body_;
    Clock::time_point body_receipt_{};
    int64_t alignment_stamp_ = 0;
    int64_t last_stamp_ = 0;
    std::string state_;
    Json metadata_ = Json::object();
    std::vector<Eigen::Vector3d> route_;
    std::vector<double> arc_;
    double progress_ = 0.0;

    std::mutex mutex_;
    std::condition_variable changed_;
    std::optional<Request> pending_;
    std::optional<Result> result_;
    uint64_t request_id_ = 0;
    bool closing_ = false;
    std::thread worker_;
};

} // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int status = EXIT_SUCCESS;
    try
    {
        py::scoped_interpreter interpreter(false);
        py::gil_scoped_release release;
        rclcpp::spin(std::make_shared<GlobalRoute>(ReadSiteDefaults(argc, argv)));
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(rclcpp::get_logger("navigation_global_route"), "%s", error.what());
        status = EXIT_FAILURE;
    }
    rclcpp::shutdown();
    return status;
}
