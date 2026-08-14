#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <future>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using MoveGroupInterface =
    moveit::planning_interface::MoveGroupInterface;
using PlanningSceneInterface =
    moveit::planning_interface::PlanningSceneInterface;
using namespace std::chrono_literals;

namespace
{

constexpr std::size_t kArmJointCount = 6;

const std::vector<std::string> kArmJoints{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

const std::vector<std::pair<double, double>> kPhysicalLimits{
    {-2.6179, 2.6179},
    {0.0, 3.14},
    {-2.967, 0.0},
    {-1.745, 1.745},
    {-1.22, 1.22},
    {-2.09439, 2.09439}};

bool finiteValues(const std::vector<double>& values)
{
    for (const double value : values)
    {
        if (!std::isfinite(value))
        {
            return false;
        }
    }
    return true;
}

bool withinPhysicalLimits(
    const std::vector<double>& values,
    double inset)
{
    if (values.size() != kArmJointCount || !finiteValues(values))
    {
        return false;
    }
    for (std::size_t index = 0; index < values.size(); ++index)
    {
        const auto& bounds = kPhysicalLimits[index];
        if (values[index] < bounds.first + inset ||
            values[index] > bounds.second - inset)
        {
            return false;
        }
    }
    return true;
}

moveit_msgs::msg::Constraints physicalJointConstraints(double inset)
{
    moveit_msgs::msg::Constraints constraints;
    constraints.name = "active_observation_physical_joint_limits";
    for (std::size_t index = 0; index < kArmJoints.size(); ++index)
    {
        const double lower = kPhysicalLimits[index].first + inset;
        const double upper = kPhysicalLimits[index].second - inset;
        moveit_msgs::msg::JointConstraint constraint;
        constraint.joint_name = kArmJoints[index];
        constraint.position = 0.5 * (lower + upper);
        constraint.tolerance_below = constraint.position - lower;
        constraint.tolerance_above = upper - constraint.position;
        constraint.weight = 1.0;
        constraints.joint_constraints.push_back(constraint);
    }
    return constraints;
}

std::string jsonEscape(const std::string& value)
{
    std::ostringstream escaped;
    for (const char character : value)
    {
        if (character == '\\' || character == '"')
        {
            escaped << '\\';
        }
        escaped << character;
    }
    return escaped.str();
}

}  // namespace

class ActiveObservation
{
public:
    ActiveObservation(
        const rclcpp::Node::SharedPtr& node,
        MoveGroupInterface& arm,
        PlanningSceneInterface& scene)
        : node_(node), arm_(arm), scene_(scene)
    {
        node_->declare_parameter<std::string>(
            "raw_marker_topic", "/aruco_single/pose");
        node_->declare_parameter<std::string>(
            "camera_frame", "camera_color_optical_frame");
        node_->declare_parameter<std::string>(
            "stable_target_topic",
            "/takeaway_perception/handle_pose_base");
        node_->declare_parameter<std::string>(
            "target_topic",
            "/piper_active_observation/target");
        node_->declare_parameter<std::string>(
            "insertion_depth_topic",
            "/piper_active_observation/insertion_depth");
        node_->declare_parameter<std::string>(
            "perception_reset_service",
            "/aruco_handle_pose/reset_filter");
        node_->declare_parameter<std::string>(
            "status_topic", "/piper_active_observation/status");
        node_->declare_parameter<std::string>(
            "camera_collision_object_id", "piper_d435_collision");
        node_->declare_parameter<double>("raw_marker_timeout", 0.50);
        node_->declare_parameter<double>("minimum_marker_depth", 0.10);
        node_->declare_parameter<double>("stable_target_max_age", 1.0);
        node_->declare_parameter<double>(
            "perception_reset_timeout_seconds", 5.0);
        node_->declare_parameter<double>("waypoint_dwell_seconds", 4.0);
        node_->declare_parameter<double>("planning_time", 8.0);
        node_->declare_parameter<int>("planning_attempts", 10);
        node_->declare_parameter<double>(
            "velocity_scaling_factor", 0.06);
        node_->declare_parameter<double>(
            "acceleration_scaling_factor", 0.01);
        node_->declare_parameter<double>(
            "physical_joint_limit_inset", 0.0005);
        node_->declare_parameter<double>("safe_park_tolerance", 0.08);
        node_->declare_parameter<bool>(
            "return_to_safe_park_on_found", false);
        node_->declare_parameter<int>("max_scan_cycles", 1);
        node_->declare_parameter<std::vector<double>>(
            "safe_park_joints",
            {0.0, 0.10, -0.10, 0.0, 0.35, 0.0});
        node_->declare_parameter<std::vector<double>>(
            "scan_waypoints",
            {
                0.0, 0.10, -0.10, 0.0, 0.0, 0.0,
               -0.55, 0.10, -0.10, 0.0, 0.0, 0.0,
                0.0, 0.10, -0.10, 0.0, 0.0, 0.0,
                0.55, 0.10, -0.10, 0.0, 0.0, 0.0,
                0.0, 0.10, -0.10, 0.0, -0.35, 0.0,
               -0.45, 0.10, -0.10, 0.0, -0.35, 0.0,
                0.0, 0.10, -0.10, 0.0, -0.35, 0.0,
                0.45, 0.10, -0.10, 0.0, -0.35, 0.0,
                0.0, 0.10, -0.10, 0.0, 0.35, 0.0});
        node_->declare_parameter<std::vector<double>>(
            "waypoint_insertion_depths", std::vector<double>{});

        raw_marker_timeout_ = positive("raw_marker_timeout");
        minimum_marker_depth_ = positive("minimum_marker_depth");
        stable_target_max_age_ = positive("stable_target_max_age");
        perception_reset_timeout_seconds_ = positive(
            "perception_reset_timeout_seconds");
        waypoint_dwell_seconds_ = positive("waypoint_dwell_seconds");
        planning_time_ = positive("planning_time");
        velocity_scaling_factor_ = positive("velocity_scaling_factor");
        acceleration_scaling_factor_ = positive(
            "acceleration_scaling_factor");
        joint_limit_inset_ = nonnegative("physical_joint_limit_inset");
        safe_park_tolerance_ = positive("safe_park_tolerance");
        return_to_safe_park_on_found_ = node_->get_parameter(
            "return_to_safe_park_on_found").as_bool();
        planning_attempts_ = positiveInteger("planning_attempts");
        max_scan_cycles_ = positiveInteger("max_scan_cycles");
        camera_collision_object_id_ = stringParameter(
            "camera_collision_object_id");
        camera_frame_ = stringParameter("camera_frame");
        safe_park_joints_ = node_->get_parameter(
            "safe_park_joints").as_double_array();
        const auto flattened = node_->get_parameter(
            "scan_waypoints").as_double_array();
        waypoint_insertion_depths_ = node_->get_parameter(
            "waypoint_insertion_depths").as_double_array();

        if (velocity_scaling_factor_ > 0.06 ||
            acceleration_scaling_factor_ > 0.02)
        {
            throw std::invalid_argument(
                "Active-observation velocity/acceleration scales must not "
                "exceed 0.06/0.02.");
        }
        if (joint_limit_inset_ > 0.01)
        {
            throw std::invalid_argument(
                "physical_joint_limit_inset must be in [0, 0.01].");
        }
        if (safe_park_tolerance_ > 0.15)
        {
            throw std::invalid_argument(
                "safe_park_tolerance must not exceed 0.15 rad.");
        }
        if (!withinPhysicalLimits(safe_park_joints_, joint_limit_inset_))
        {
            throw std::invalid_argument(
                "safe_park_joints violate the physical joint envelope.");
        }
        if (flattened.empty() ||
            flattened.size() % kArmJointCount != 0 ||
            flattened.size() > 108)
        {
            throw std::invalid_argument(
                "scan_waypoints must contain 1-18 flattened six-joint "
                "targets.");
        }
        for (std::size_t offset = 0;
             offset < flattened.size();
             offset += kArmJointCount)
        {
            std::vector<double> waypoint(
                flattened.begin() + offset,
                flattened.begin() + offset + kArmJointCount);
            if (!withinPhysicalLimits(waypoint, joint_limit_inset_))
            {
                throw std::invalid_argument(
                    "A scan waypoint violates the physical joint envelope.");
            }
            waypoints_.push_back(std::move(waypoint));
        }
        if (!waypoint_insertion_depths_.empty() &&
            waypoint_insertion_depths_.size() != waypoints_.size())
        {
            throw std::invalid_argument(
                "waypoint_insertion_depths must be empty or contain one "
                "depth for every scan waypoint.");
        }
        for (const double depth : waypoint_insertion_depths_)
        {
            if (!std::isfinite(depth) || depth < 0.005 || depth > 0.05)
            {
                throw std::invalid_argument(
                    "Each waypoint insertion depth must be in "
                    "[0.005, 0.05] m.");
            }
        }

        const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
        const auto latched = rclcpp::QoS(rclcpp::KeepLast(1))
            .reliable().transient_local();
        target_publisher_ = node_->create_publisher<
            geometry_msgs::msg::PoseStamped>(
                stringParameter("target_topic"), latched);
        insertion_depth_publisher_ = node_->create_publisher<
            std_msgs::msg::Float64MultiArray>(
                stringParameter("insertion_depth_topic"), latched);
        perception_reset_client_ =
            node_->create_client<std_srvs::srv::Trigger>(
                stringParameter("perception_reset_service"));
        raw_marker_subscription_ =
            node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                stringParameter("raw_marker_topic"),
                reliable,
                [this](const geometry_msgs::msg::PoseStamped& message)
                {
                    onRawMarker(message);
                });
        stable_target_subscription_ =
            node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                stringParameter("stable_target_topic"),
                latched,
                [this](const geometry_msgs::msg::PoseStamped& message)
                {
                    if (accept_stable_target_.load() &&
                        target_latch_armed_.load() &&
                        !executing_.load() && rawMarkerFresh() &&
                        freshStableTarget(message))
                    {
                        {
                            std::lock_guard<std::mutex> lock(
                                pending_target_mutex_);
                            pending_target_ = message;
                        }
                        stable_target_seen_.store(true);
                        accept_stable_target_.store(false);
                    }
                });
        status_publisher_ = node_->create_publisher<std_msgs::msg::String>(
            stringParameter("status_topic"), latched);
        start_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "~/start",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr response)
            {
                start(response);
            });
        stop_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "~/stop",
            [this](
                const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr response)
            {
                stop(response);
            });

        publishStatus("IDLE", "waiting_for_supervised_start", false, -1, 0);
    }

    ~ActiveObservation()
    {
        cancel_requested_.store(true);
        arm_.stop();
        std::lock_guard<std::mutex> lock(worker_mutex_);
        if (worker_.joinable())
        {
            worker_.join();
        }
    }

private:
    double positive(const std::string& name) const
    {
        const double value = node_->get_parameter(name).as_double();
        if (!std::isfinite(value) || value <= 0.0)
        {
            throw std::invalid_argument(name + " must be positive.");
        }
        return value;
    }

    double nonnegative(const std::string& name) const
    {
        const double value = node_->get_parameter(name).as_double();
        if (!std::isfinite(value) || value < 0.0)
        {
            throw std::invalid_argument(name + " must be nonnegative.");
        }
        return value;
    }

    int positiveInteger(const std::string& name) const
    {
        const auto value = node_->get_parameter(name).as_int();
        if (value < 1 || value > 100)
        {
            throw std::invalid_argument(name + " must be in [1, 100].");
        }
        return static_cast<int>(value);
    }

    std::string stringParameter(const std::string& name) const
    {
        const auto value = node_->get_parameter(name).as_string();
        if (value.empty())
        {
            throw std::invalid_argument(name + " must not be empty.");
        }
        return value;
    }

    static std::int64_t steadyNowNs()
    {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static std::string normalizedFrame(const std::string& frame)
    {
        if (!frame.empty() && frame.front() == '/')
        {
            return frame.substr(1);
        }
        return frame;
    }

    void onRawMarker(const geometry_msgs::msg::PoseStamped& message)
    {
        const auto& position = message.pose.position;
        if (normalizedFrame(message.header.frame_id) !=
                normalizedFrame(camera_frame_) ||
            !std::isfinite(position.x) || !std::isfinite(position.y) ||
            !std::isfinite(position.z) ||
            position.z < minimum_marker_depth_)
        {
            return;
        }

        last_raw_marker_ns_.store(steadyNowNs());
    }

    bool rawMarkerFresh() const
    {
        const auto stamp = last_raw_marker_ns_.load();
        if (stamp <= 0)
        {
            return false;
        }
        const double age = static_cast<double>(steadyNowNs() - stamp) * 1e-9;
        return age >= 0.0 && age <= raw_marker_timeout_;
    }

    bool freshStableTarget(
        const geometry_msgs::msg::PoseStamped& message) const
    {
        const rclcpp::Time stamp(message.header.stamp);
        if (stamp.nanoseconds() == 0)
        {
            return false;
        }
        const double age = (node_->now() - stamp).seconds();
        return age >= -0.10 && age <= stable_target_max_age_;
    }

    bool nearSafePark(const std::vector<double>& current) const
    {
        if (current.size() != safe_park_joints_.size())
        {
            return false;
        }
        for (std::size_t index = 0; index < current.size(); ++index)
        {
            if (std::abs(current[index] - safe_park_joints_[index]) >
                safe_park_tolerance_)
            {
                return false;
            }
        }
        return true;
    }

    bool cameraCollisionReady()
    {
        const auto deadline = std::chrono::steady_clock::now() + 5s;
        while (rclcpp::ok() &&
               std::chrono::steady_clock::now() < deadline)
        {
            const auto attached = scene_.getAttachedObjects(
                {camera_collision_object_id_});
            if (attached.count(camera_collision_object_id_) == 1)
            {
                return true;
            }
            std::this_thread::sleep_for(100ms);
        }
        return false;
    }

    void start(const std_srvs::srv::Trigger::Response::SharedPtr& response)
    {
        std::lock_guard<std::mutex> lock(worker_mutex_);
        if (active_.load())
        {
            response->success = false;
            response->message = "Active observation is already running.";
            return;
        }
        if (worker_.joinable())
        {
            worker_.join();
        }
        cancel_requested_.store(false);
        stable_target_seen_.store(false);
        target_latch_armed_.store(true);
        accept_stable_target_.store(false);
        last_raw_marker_ns_.store(0);
        {
            std::lock_guard<std::mutex> target_lock(
                pending_target_mutex_);
            pending_target_ = geometry_msgs::msg::PoseStamped();
        }
        active_.store(true);
        worker_ = std::thread([this]() { run(); });
        response->success = true;
        response->message =
            "Active observation accepted; validating safe_park start state.";
    }

    void stop(const std_srvs::srv::Trigger::Response::SharedPtr& response)
    {
        cancel_requested_.store(true);
        target_latch_armed_.store(false);
        accept_stable_target_.store(false);
        arm_.stop();
        response->success = true;
        response->message =
            "Active-observation stop requested; no new waypoint will run.";
    }

    bool resetPerceptionFilter(int waypoint, int cycle)
    {
        accept_stable_target_.store(false);
        stable_target_seen_.store(false);
        {
            std::lock_guard<std::mutex> lock(pending_target_mutex_);
            pending_target_ = geometry_msgs::msg::PoseStamped();
        }
        publishStatus(
            "RESETTING_PERCEPTION_FILTER",
            "discarding_samples_collected_while_the_arm_was_moving",
            true,
            waypoint,
            cycle);
        const auto timeout = std::chrono::duration<double>(
            perception_reset_timeout_seconds_);
        if (!perception_reset_client_->wait_for_service(timeout))
        {
            return false;
        }
        auto future = perception_reset_client_->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>());
        if (future.wait_for(timeout) != std::future_status::ready)
        {
            return false;
        }
        try
        {
            const auto response = future.get();
            if (!response || !response->success)
            {
                return false;
            }
        }
        catch (const std::exception&)
        {
            return false;
        }
        accept_stable_target_.store(true);
        return true;
    }

    bool waitForRecognition(double seconds, int waypoint, int cycle)
    {
        publishStatus(
            "HOLDING_FOR_RECOGNITION",
            "camera_stationary_collecting_stable_target",
            true,
            waypoint,
            cycle);
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(seconds);
        while (rclcpp::ok() &&
               std::chrono::steady_clock::now() < deadline)
        {
            if (stable_target_seen_.load())
            {
                return true;
            }
            if (cancel_requested_.load() && !stable_target_seen_.load())
            {
                return false;
            }
            std::this_thread::sleep_for(50ms);
        }
        return stable_target_seen_.load();
    }

    bool returnToSafePark(int waypoint, int cycle)
    {
        accept_stable_target_.store(false);
        publishStatus(
            "RETURNING_TO_SAFE_PARK",
            "stable_target_buffered_before_pick_planning",
            true,
            waypoint,
            cycle);

        if (nearSafePark(arm_.getCurrentJointValues()))
        {
            return true;
        }

        arm_.stop();
        arm_.clearPoseTargets();
        arm_.setStartStateToCurrentState();
        if (!arm_.setJointValueTarget(safe_park_joints_))
        {
            return false;
        }
        MoveGroupInterface::Plan plan;
        if (arm_.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
        {
            return false;
        }
        executing_.store(true);
        const auto result = arm_.execute(plan);
        executing_.store(false);
        arm_.stop();
        return result == moveit::core::MoveItErrorCode::SUCCESS &&
            nearSafePark(arm_.getCurrentJointValues());
    }

    bool publishBufferedTarget(int waypoint)
    {
        geometry_msgs::msg::PoseStamped target;
        {
            std::lock_guard<std::mutex> lock(pending_target_mutex_);
            target = pending_target_;
        }
        if (!stable_target_seen_.load() ||
            target.header.frame_id.empty())
        {
            return false;
        }
        // The coordinates were measured while stationary and are expressed
        // in base_link. Refresh the publication time when the completed
        // observation pose is handed directly to grasp planning.
        target.header.stamp = node_->now();
        if (!waypoint_insertion_depths_.empty())
        {
            if (waypoint < 0 ||
                static_cast<std::size_t>(waypoint) >=
                    waypoint_insertion_depths_.size())
            {
                return false;
            }
            std_msgs::msg::Float64MultiArray selection;
            selection.data = {
                static_cast<double>(waypoint),
                waypoint_insertion_depths_[waypoint]
            };
            insertion_depth_publisher_->publish(selection);
            RCLCPP_INFO(
                node_->get_logger(),
                "Selected %.3f m insertion depth from observation "
                "waypoint %d.",
                waypoint_insertion_depths_[waypoint],
                waypoint);
        }
        target_publisher_->publish(target);
        target_latch_armed_.store(false);
        return true;
    }

    void run()
    {
        const auto finish = [this](
            const std::string& state,
            const std::string& detail,
            int waypoint,
            int cycle)
        {
            arm_.stop();
            executing_.store(false);
            active_.store(false);
            target_latch_armed_.store(false);
            accept_stable_target_.store(false);
            publishStatus(state, detail, false, waypoint, cycle);
        };

        publishStatus(
            "VALIDATING_START", "reading_current_joint_state", true, -1, 0);
        const auto current = arm_.getCurrentJointValues();
        if (!nearSafePark(current))
        {
            finish(
                "REJECTED_START_STATE",
                "arm_is_not_within_safe_park_tolerance",
                -1,
                0);
            return;
        }
        publishStatus(
            "VALIDATING_COLLISION_MODEL",
            "requiring_attached_d435_collision_object",
            true,
            -1,
            0);
        if (!cameraCollisionReady())
        {
            finish(
                "ERROR_COLLISION_MODEL",
                "padded_d435_collision_object_is_not_attached",
                -1,
                0);
            return;
        }
        arm_.setPoseReferenceFrame("base_link");
        arm_.setPlanningTime(planning_time_);
        arm_.setNumPlanningAttempts(planning_attempts_);
        arm_.setMaxVelocityScalingFactor(velocity_scaling_factor_);
        arm_.setMaxAccelerationScalingFactor(acceleration_scaling_factor_);
        arm_.setPathConstraints(physicalJointConstraints(joint_limit_inset_));

        for (int cycle = 1; cycle <= max_scan_cycles_; ++cycle)
        {
            for (std::size_t index = 0; index < waypoints_.size(); ++index)
            {
                if (cancel_requested_.load())
                {
                    finish(
                        "STOPPED", "stop_requested", index, cycle);
                    return;
                }
                arm_.stop();
                arm_.clearPoseTargets();
                arm_.setStartStateToCurrentState();
                if (!arm_.setJointValueTarget(waypoints_[index]))
                {
                    finish(
                        "ERROR_TARGET",
                        "waypoint_rejected_by_robot_model",
                        index,
                        cycle);
                    return;
                }

                publishStatus(
                    "PLANNING",
                    "collision_checking_observation_waypoint",
                    true,
                    index,
                    cycle);
                MoveGroupInterface::Plan plan;
                if (arm_.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
                {
                    finish(
                        "ERROR_PLANNING",
                        "moveit_could_not_plan_observation_waypoint",
                        index,
                        cycle);
                    return;
                }

                publishStatus(
                    "MOVING",
                    "executing_guarded_observation_waypoint",
                    true,
                    index,
                    cycle);
                accept_stable_target_.store(false);
                executing_.store(true);
                const auto result = arm_.execute(plan);
                executing_.store(false);
                arm_.stop();

                if (cancel_requested_.load())
                {
                    finish(
                        "STOPPED", "stop_requested", index, cycle);
                    return;
                }
                if (result != moveit::core::MoveItErrorCode::SUCCESS)
                {
                    finish(
                        "ERROR_EXECUTION",
                        "guarded_bridge_rejected_or_aborted_waypoint",
                        index,
                        cycle);
                    return;
                }

                if (!resetPerceptionFilter(index, cycle))
                {
                    finish(
                        "ERROR_PERCEPTION_RESET",
                        "could_not_clear_motion_filter_samples",
                        index,
                        cycle);
                    return;
                }
                const bool stable_at_waypoint = waitForRecognition(
                    waypoint_dwell_seconds_, index, cycle);
                accept_stable_target_.store(false);
                if (stable_at_waypoint)
                {
                    if (return_to_safe_park_on_found_ &&
                        !returnToSafePark(index, cycle))
                    {
                        finish(
                            "ERROR_RETURN_TO_SAFE_PARK",
                            "stable_target_buffered_but_safe_park_failed",
                            index,
                            cycle);
                        return;
                    }
                    if (return_to_safe_park_on_found_)
                    {
                        publishStatus(
                            "SAFE_PARK_READY",
                            "return_confirmed_before_target_publication",
                            true,
                            index,
                            cycle);
                    }
                    else
                    {
                        publishStatus(
                            "SEARCH_POSE_READY",
                            "current_search_pose_is_grasp_planning_start",
                            true,
                            index,
                            cycle);
                    }
                    if (!publishBufferedTarget(static_cast<int>(index)))
                    {
                        finish(
                            "ERROR_TARGET_LATCH",
                            "buffered_stable_target_was_unavailable",
                            index,
                            cycle);
                        return;
                    }
                    finish(
                        "FOUND",
                        return_to_safe_park_on_found_
                            ? "stable_target_published_after_safe_park"
                            : "stable_target_published_from_search_pose",
                        index,
                        cycle);
                    return;
                }
            }
        }
        finish(
            "EXHAUSTED",
            "scan_completed_and_returned_to_safe_park_without_marker",
            static_cast<int>(waypoints_.size()) - 1,
            max_scan_cycles_);
    }

    void publishStatus(
        const std::string& state,
        const std::string& detail,
        bool active,
        int waypoint,
        int cycle)
    {
        std::ostringstream payload;
        payload << std::boolalpha << std::fixed << std::setprecision(3)
                << "{\"interface_version\":"
                << "\"piper_active_observation/v3\","
                << "\"state\":\"" << jsonEscape(state) << "\","
                << "\"detail\":\"" << jsonEscape(detail) << "\","
                << "\"active\":" << active << ','
                << "\"raw_marker_fresh\":" << rawMarkerFresh() << ','
                << "\"stable_target_seen\":"
                << stable_target_seen_.load() << ','
                << "\"waypoint_index\":" << waypoint << ','
                << "\"waypoint_count\":" << waypoints_.size() << ','
                << "\"scan_cycle\":" << cycle << ','
                << "\"max_scan_cycles\":" << max_scan_cycles_
                << '}';
        std_msgs::msg::String message;
        message.data = payload.str();
        status_publisher_->publish(message);
        RCLCPP_INFO(
            node_->get_logger(),
            "ACTIVE_OBSERVATION %s: %s (waypoint=%d, cycle=%d)",
            state.c_str(), detail.c_str(), waypoint, cycle);
    }

    rclcpp::Node::SharedPtr node_;
    MoveGroupInterface& arm_;
    PlanningSceneInterface& scene_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
        raw_marker_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
        stable_target_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr
        target_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr
        insertion_depth_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr
        perception_reset_client_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;

    double raw_marker_timeout_ = 0.50;
    double minimum_marker_depth_ = 0.10;
    double stable_target_max_age_ = 1.0;
    double perception_reset_timeout_seconds_ = 5.0;
    double waypoint_dwell_seconds_ = 4.0;
    double planning_time_ = 8.0;
    double velocity_scaling_factor_ = 0.06;
    double acceleration_scaling_factor_ = 0.01;
    double joint_limit_inset_ = 0.0005;
    double safe_park_tolerance_ = 0.08;
    bool return_to_safe_park_on_found_ = false;
    int planning_attempts_ = 10;
    int max_scan_cycles_ = 1;
    std::string camera_collision_object_id_;
    std::string camera_frame_;
    std::vector<double> safe_park_joints_;
    std::vector<std::vector<double>> waypoints_;
    std::vector<double> waypoint_insertion_depths_;

    std::atomic<bool> active_{false};
    std::atomic<bool> executing_{false};
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> stable_target_seen_{false};
    std::atomic<bool> target_latch_armed_{false};
    std::atomic<bool> accept_stable_target_{false};
    std::atomic<std::int64_t> last_raw_marker_ns_{0};
    geometry_msgs::msg::PoseStamped pending_target_;
    std::mutex pending_target_mutex_;
    std::mutex worker_mutex_;
    std::thread worker_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "piper_active_observation",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(
            false));
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });

    int return_code = 0;
    try
    {
        MoveGroupInterface arm(node, "arm");
        PlanningSceneInterface scene;
        ActiveObservation observer(node, arm, scene);
        spin_thread.join();
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(node->get_logger(), "%s", error.what());
        return_code = 1;
        rclcpp::shutdown();
        if (spin_thread.joinable())
        {
            spin_thread.join();
        }
    }
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return return_code;
}
