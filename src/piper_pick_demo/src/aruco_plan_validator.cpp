#include <chrono>
#include <cmath>
#include <condition_variable>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;
using MoveGroupInterface =
    moveit::planning_interface::MoveGroupInterface;

struct SharedPose
{
    std::mutex mutex;
    std::condition_variable condition;
    std::optional<geometry_msgs::msg::PoseStamped> latest;
};

static bool finitePose(const geometry_msgs::msg::PoseStamped& message)
{
    const auto& position = message.pose.position;
    const auto& orientation = message.pose.orientation;
    return
        std::isfinite(position.x) &&
        std::isfinite(position.y) &&
        std::isfinite(position.z) &&
        std::isfinite(orientation.x) &&
        std::isfinite(orientation.y) &&
        std::isfinite(orientation.z) &&
        std::isfinite(orientation.w);
}

static void publishResult(
    const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr& publisher,
    bool success,
    const std::string& state,
    const geometry_msgs::msg::PoseStamped* marker,
    const geometry_msgs::msg::PoseStamped* goal,
    double planning_time,
    std::size_t trajectory_points,
    bool motion_executed = false)
{
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(6);
    stream
        << "{\"interface_version\":\"aruco_plan_validation/v1\","
        << "\"success\":" << (success ? "true" : "false") << ','
        << "\"state\":\"" << state << "\","
        << "\"motion_executed\":"
        << (motion_executed ? "true" : "false") << ','
        << "\"planning_time_seconds\":" << planning_time << ','
        << "\"trajectory_points\":" << trajectory_points;
    if (marker != nullptr)
    {
        stream
            << ",\"marker_xyz\":["
            << marker->pose.position.x << ','
            << marker->pose.position.y << ','
            << marker->pose.position.z << ']';
    }
    if (goal != nullptr)
    {
        stream
            << ",\"goal_xyz\":["
            << goal->pose.position.x << ','
            << goal->pose.position.y << ','
            << goal->pose.position.z << ']';
    }
    stream << '}';
    std_msgs::msg::String message;
    message.data = stream.str();
    publisher->publish(message);
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("aruco_plan_validator");

    const std::string pose_topic = node->declare_parameter<std::string>(
        "marker_pose_topic", "/takeaway_perception/bag_pose");
    const std::string expected_frame = node->declare_parameter<std::string>(
        "expected_frame", "base_link");
    const std::string planning_group = node->declare_parameter<std::string>(
        "planning_group", "arm");
    const std::string end_effector_link =
        node->declare_parameter<std::string>(
            "end_effector_link", "tcp_link");
    const std::string goal_topic = node->declare_parameter<std::string>(
        "goal_topic", "/aruco_plan_validation/goal_pose");
    const std::string status_topic = node->declare_parameter<std::string>(
        "status_topic", "/aruco_plan_validation/status");
    const double pose_timeout = node->declare_parameter<double>(
        "pose_timeout_seconds", 30.0);
    const double max_pose_age = node->declare_parameter<double>(
        "max_pose_age_seconds", 1.0);
    const double marker_standoff = node->declare_parameter<double>(
        "marker_standoff", 0.18);
    const double planning_time = node->declare_parameter<double>(
        "planning_time_seconds", 8.0);
    const int planning_attempts = node->declare_parameter<int>(
        "planning_attempts", 10);
    const bool execute_trajectory = node->declare_parameter<bool>(
        "execute_trajectory", false);

    auto finish = [](int code)
    {
        if (rclcpp::ok())
        {
            rclcpp::shutdown();
        }
        return code;
    };
    if (
        pose_topic.empty() || expected_frame.empty() ||
        planning_group.empty() || end_effector_link.empty() ||
        !std::isfinite(pose_timeout) || pose_timeout <= 0.0 ||
        !std::isfinite(max_pose_age) || max_pose_age <= 0.0 ||
        !std::isfinite(marker_standoff) || marker_standoff <= 0.02 ||
        !std::isfinite(planning_time) || planning_time <= 0.0 ||
        planning_attempts <= 0)
    {
        RCLCPP_FATAL(node->get_logger(), "Invalid validation parameters.");
        return finish(2);
    }

    rclcpp::QoS latched_qos(1);
    latched_qos.reliable().transient_local();
    auto goal_publisher = node->create_publisher<
        geometry_msgs::msg::PoseStamped>(goal_topic, latched_qos);
    auto status_publisher = node->create_publisher<std_msgs::msg::String>(
        status_topic, latched_qos);

    auto shared_pose = std::make_shared<SharedPose>();
    auto subscription = node->create_subscription<
        geometry_msgs::msg::PoseStamped>(
        pose_topic,
        rclcpp::QoS(10).reliable(),
        [shared_pose](const geometry_msgs::msg::PoseStamped::SharedPtr message)
        {
            {
                std::lock_guard<std::mutex> lock(shared_pose->mutex);
                shared_pose->latest = *message;
            }
            shared_pose->condition.notify_all();
        });
    (void)subscription;

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });

    RCLCPP_INFO(
        node->get_logger(),
        "Waiting up to %.1f s for a stable simulated marker pose on %s.",
        pose_timeout,
        pose_topic.c_str());
    std::optional<geometry_msgs::msg::PoseStamped> marker;
    {
        std::unique_lock<std::mutex> lock(shared_pose->mutex);
        shared_pose->condition.wait_for(
            lock,
            std::chrono::duration<double>(pose_timeout),
            [&shared_pose]() { return shared_pose->latest.has_value(); });
        marker = shared_pose->latest;
    }
    if (!marker)
    {
        publishResult(
            status_publisher, false, "pose_timeout", nullptr, nullptr,
            0.0, 0);
        RCLCPP_ERROR(node->get_logger(), "No stable marker pose arrived.");
        executor.cancel();
        spin_thread.join();
        return finish(1);
    }

    if (
        marker->header.frame_id != expected_frame ||
        !finitePose(*marker))
    {
        publishResult(
            status_publisher, false, "invalid_marker_pose", &*marker,
            nullptr, 0.0, 0);
        RCLCPP_ERROR(
            node->get_logger(),
            "Marker pose is invalid or in frame '%s' instead of '%s'.",
            marker->header.frame_id.c_str(),
            expected_frame.c_str());
        executor.cancel();
        spin_thread.join();
        return finish(1);
    }
    const auto pose_age = [&node](
        const geometry_msgs::msg::PoseStamped& message)
    {
        const rclcpp::Time stamp(message.header.stamp, RCL_ROS_TIME);
        return (node->now() - stamp).seconds();
    };
    double age = pose_age(*marker);
    if (std::isfinite(age) && age < -0.1)
    {
        // A node created while Gazebo is already running can receive the
        // pose before its use_sim_time clock subscription has caught up.
        // Keep accepting newer poses while the executor synchronizes
        // /clock, instead of rejecting a valid observation as "future".
        RCLCPP_WARN(
            node->get_logger(),
            "Marker arrived %.3f s ahead of the local simulation clock; "
            "waiting for /clock synchronization.",
            -age);
        const auto clock_deadline =
            std::chrono::steady_clock::now() + 5s;
        while (
            rclcpp::ok() && age < -0.1 &&
            std::chrono::steady_clock::now() < clock_deadline)
        {
            {
                std::unique_lock<std::mutex> lock(shared_pose->mutex);
                shared_pose->condition.wait_for(lock, 100ms);
                marker = shared_pose->latest;
            }
            age = pose_age(*marker);
        }
    }
    if (!std::isfinite(age) || age < -0.1 || age > max_pose_age)
    {
        publishResult(
            status_publisher, false, "stale_marker_pose", &*marker,
            nullptr, 0.0, 0);
        RCLCPP_ERROR(
            node->get_logger(),
            "Marker pose age %.3f s exceeds the %.3f s limit.",
            age,
            max_pose_age);
        executor.cancel();
        spin_thread.join();
        return finish(1);
    }

    MoveGroupInterface arm(node, planning_group);
    arm.setPoseReferenceFrame(expected_frame);
    arm.setEndEffectorLink(end_effector_link);
    arm.setPlanningTime(planning_time);
    arm.setNumPlanningAttempts(planning_attempts);
    arm.setStartStateToCurrentState();

    const auto current = arm.getCurrentPose(end_effector_link);
    const double delta_x =
        current.pose.position.x - marker->pose.position.x;
    const double delta_y =
        current.pose.position.y - marker->pose.position.y;
    const double delta_z =
        current.pose.position.z - marker->pose.position.z;
    const double distance = std::sqrt(
        delta_x * delta_x + delta_y * delta_y + delta_z * delta_z);
    if (!std::isfinite(distance) || distance <= marker_standoff + 0.02)
    {
        publishResult(
            status_publisher, false, "invalid_marker_distance", &*marker,
            nullptr, 0.0, 0);
        RCLCPP_ERROR(
            node->get_logger(),
            "TCP-marker distance %.3f m is too small for %.3f m standoff.",
            distance,
            marker_standoff);
        executor.cancel();
        spin_thread.join();
        return finish(1);
    }

    geometry_msgs::msg::PoseStamped goal = current;
    goal.header.stamp = node->now();
    goal.header.frame_id = expected_frame;
    const double ratio = marker_standoff / distance;
    goal.pose.position.x = marker->pose.position.x + ratio * delta_x;
    goal.pose.position.y = marker->pose.position.y + ratio * delta_y;
    goal.pose.position.z = marker->pose.position.z + ratio * delta_z;
    goal_publisher->publish(goal);

    arm.setPoseTarget(goal.pose, end_effector_link);
    MoveGroupInterface::Plan plan;
    const bool planned =
        arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    arm.clearPoseTargets();
    const std::size_t point_count =
        plan.trajectory_.joint_trajectory.points.size();

    bool motion_executed = false;
    bool execution_succeeded = false;
    if (planned && execute_trajectory)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Plan succeeded; executing %zu trajectory points in Gazebo.",
            point_count);
        execution_succeeded =
            arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
        motion_executed = execution_succeeded;
    }

    const bool succeeded =
        planned && (!execute_trajectory || execution_succeeded);
    const std::string state = !planned
        ? "plan_failed"
        : (!execute_trajectory
            ? "plan_success"
            : (execution_succeeded
                ? "execution_success"
                : "execution_failed"));
    publishResult(
        status_publisher,
        succeeded,
        state,
        &*marker,
        &goal,
        plan.planning_time_,
        point_count,
        motion_executed);

    if (planned && !execute_trajectory)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "ARUCO_PLAN_SUCCESS marker=(%.4f, %.4f, %.4f) "
            "goal=(%.4f, %.4f, %.4f) points=%zu. "
            "Trajectory was NOT executed.",
            marker->pose.position.x,
            marker->pose.position.y,
            marker->pose.position.z,
            goal.pose.position.x,
            goal.pose.position.y,
            goal.pose.position.z,
            point_count);
    }
    else if (execution_succeeded)
    {
        const auto reached = arm.getCurrentPose(end_effector_link);
        RCLCPP_INFO(
            node->get_logger(),
            "ARUCO_EXECUTION_SUCCESS marker=(%.4f, %.4f, %.4f) "
            "goal=(%.4f, %.4f, %.4f) reached=(%.4f, %.4f, %.4f) "
            "points=%zu.",
            marker->pose.position.x,
            marker->pose.position.y,
            marker->pose.position.z,
            goal.pose.position.x,
            goal.pose.position.y,
            goal.pose.position.z,
            reached.pose.position.x,
            reached.pose.position.y,
            reached.pose.position.z,
            point_count);
    }
    else
    {
        RCLCPP_ERROR(
            node->get_logger(),
            planned
                ? "ARUCO_EXECUTION_FAILED."
                : "ARUCO_PLAN_FAILED. No trajectory was executed.");
    }

    // Keep transient-local status and goal publishers available for the
    // experiment observer until the launch is stopped.
    while (rclcpp::ok())
    {
        std::this_thread::sleep_for(200ms);
    }
    executor.cancel();
    spin_thread.join();
    return succeeded ? 0 : 1;
}
