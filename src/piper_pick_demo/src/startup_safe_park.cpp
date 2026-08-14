#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <piper_msgs/srv/enable.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace
{
using namespace std::chrono_literals;
using MoveGroupInterface =
    moveit::planning_interface::MoveGroupInterface;
using PlanningSceneInterface =
    moveit::planning_interface::PlanningSceneInterface;

std::string jsonEscape(const std::string& value)
{
    std::ostringstream escaped;
    for (const char character : value)
    {
        if (character == '\\' || character == '"')
        {
            escaped << '\\';
        }
        if (character == '\n' || character == '\r')
        {
            escaped << ' ';
        }
        else
        {
            escaped << character;
        }
    }
    return escaped.str();
}

bool finiteVector(const std::vector<double>& values)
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

}  // namespace

class StartupSafePark
{
public:
    StartupSafePark(
        const rclcpp::Node::SharedPtr& node,
        MoveGroupInterface& arm,
        PlanningSceneInterface& scene)
        : node_(node), arm_(arm), scene_(scene)
    {
        node_->declare_parameter<std::string>(
            "status_topic", "/piper_startup_safe_park/status");
        node_->declare_parameter<std::string>(
            "enable_service", "/enable_srv");
        node_->declare_parameter<std::string>(
            "bridge_enable_service",
            "/piper_real_trajectory_bridge/set_execution_enabled");
        node_->declare_parameter<std::string>(
            "camera_collision_object_id", "piper_d435_collision");
        node_->declare_parameter<std::vector<double>>(
            "safe_park_joints",
            {0.0, 0.10, -0.10, 0.0, 0.35, 0.0});
        node_->declare_parameter<double>("safe_park_tolerance", 0.05);
        node_->declare_parameter<double>("planning_time", 10.0);
        node_->declare_parameter<int>("planning_attempts", 10);
        node_->declare_parameter<double>(
            "velocity_scaling_factor", 0.03);
        node_->declare_parameter<double>(
            "acceleration_scaling_factor", 0.005);
        node_->declare_parameter<double>(
            "dependency_timeout_seconds", 30.0);
        node_->declare_parameter<double>(
            "verification_timeout_seconds", 8.0);

        status_topic_ = stringParameter("status_topic");
        enable_service_ = stringParameter("enable_service");
        bridge_enable_service_ = stringParameter(
            "bridge_enable_service");
        camera_collision_object_id_ = stringParameter(
            "camera_collision_object_id");
        safe_park_joints_ = node_->get_parameter(
            "safe_park_joints").as_double_array();
        safe_park_tolerance_ = positive("safe_park_tolerance");
        planning_time_ = positive("planning_time");
        planning_attempts_ = positiveInteger("planning_attempts");
        velocity_scaling_factor_ = positive(
            "velocity_scaling_factor");
        acceleration_scaling_factor_ = positive(
            "acceleration_scaling_factor");
        dependency_timeout_seconds_ = positive(
            "dependency_timeout_seconds");
        verification_timeout_seconds_ = positive(
            "verification_timeout_seconds");

        if (safe_park_joints_.size() != 6 ||
            !finiteVector(safe_park_joints_))
        {
            throw std::invalid_argument(
                "safe_park_joints must contain six finite values.");
        }
        if (safe_park_tolerance_ > 0.10)
        {
            throw std::invalid_argument(
                "safe_park_tolerance must not exceed 0.10 rad.");
        }
        if (velocity_scaling_factor_ > 0.03 ||
            acceleration_scaling_factor_ > 0.005)
        {
            throw std::invalid_argument(
                "Startup homing scales must not exceed 0.03/0.005.");
        }

        auto qos = rclcpp::QoS(1).reliable().transient_local();
        status_publisher_ = node_->create_publisher<std_msgs::msg::String>(
            status_topic_, qos);
        enable_client_ = node_->create_client<piper_msgs::srv::Enable>(
            enable_service_);
        bridge_client_ = node_->create_client<std_srvs::srv::SetBool>(
            bridge_enable_service_);

        arm_.setPlanningTime(planning_time_);
        arm_.setNumPlanningAttempts(planning_attempts_);
        arm_.setMaxVelocityScalingFactor(velocity_scaling_factor_);
        arm_.setMaxAccelerationScalingFactor(
            acceleration_scaling_factor_);
    }

    bool run()
    {
        publish("WAITING", "waiting_for_d435_collision_model", false, false);
        if (!waitForCameraCollision())
        {
            return fail("d435_collision_model_unavailable");
        }

        publish("WAITING", "waiting_for_current_joint_feedback", false, false);
        std::vector<double> current;
        if (!waitForCurrentJoints(current))
        {
            return fail("current_joint_feedback_unavailable");
        }

        publish("ENABLING", "requesting_physical_arm_enable", false, false);
        if (!enableArm())
        {
            return fail("physical_arm_enable_failed");
        }

        publish("ARMING_BRIDGE", "validating_feedback_and_arming_bridge",
            false, false);
        if (!setBridgeEnabled(true, dependency_timeout_seconds_))
        {
            return fail("trajectory_bridge_arm_failed");
        }
        bridge_armed_ = true;

        if (nearSafePark(current))
        {
            publish("READY", "already_at_safe_park", true, true);
            RCLCPP_INFO(
                node_->get_logger(),
                "STARTUP_SAFE_PARK READY: robot already satisfies safe_park.");
            return true;
        }

        publish("PLANNING", "planning_collision_checked_safe_park_path",
            true, false);
        arm_.stop();
        arm_.clearPoseTargets();
        arm_.setStartStateToCurrentState();
        if (!arm_.setJointValueTarget(safe_park_joints_))
        {
            return fail("safe_park_joint_target_rejected");
        }
        MoveGroupInterface::Plan plan;
        if (arm_.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
        {
            return fail("safe_park_planning_failed");
        }

        publish("MOVING", "executing_low_speed_safe_park_path", true, false);
        const auto result = arm_.execute(plan);
        arm_.stop();
        if (result != moveit::core::MoveItErrorCode::SUCCESS)
        {
            return fail("safe_park_execution_failed");
        }
        if (!waitUntilSafePark())
        {
            return fail("safe_park_feedback_verification_failed");
        }

        publish("READY", "safe_park_verified; search_may_start", true, true);
        RCLCPP_INFO(
            node_->get_logger(),
            "STARTUP_SAFE_PARK READY: low-speed homing completed and "
            "feedback was verified.");
        return true;
    }

private:
    std::string stringParameter(const std::string& name) const
    {
        const auto value = node_->get_parameter(name).as_string();
        if (value.empty())
        {
            throw std::invalid_argument(name + " must not be empty.");
        }
        return value;
    }

    double positive(const std::string& name) const
    {
        const double value = node_->get_parameter(name).as_double();
        if (!std::isfinite(value) || value <= 0.0)
        {
            throw std::invalid_argument(name + " must be finite and positive.");
        }
        return value;
    }

    int positiveInteger(const std::string& name) const
    {
        const int value = node_->get_parameter(name).as_int();
        if (value < 1)
        {
            throw std::invalid_argument(name + " must be positive.");
        }
        return value;
    }

    void publish(
        const std::string& state,
        const std::string& detail,
        bool bridge_armed,
        bool at_safe_park)
    {
        std_msgs::msg::String message;
        std::ostringstream payload;
        payload << "{\"interface_version\":\"piper_startup_safe_park/v1\""
                << ",\"state\":\"" << jsonEscape(state) << "\""
                << ",\"detail\":\"" << jsonEscape(detail) << "\""
                << ",\"bridge_armed\":"
                << (bridge_armed ? "true" : "false")
                << ",\"at_safe_park\":"
                << (at_safe_park ? "true" : "false") << "}";
        message.data = payload.str();
        status_publisher_->publish(message);
    }

    bool fail(const std::string& detail)
    {
        arm_.stop();
        bool locked = true;
        if (bridge_armed_)
        {
            locked = setBridgeEnabled(false, 5.0);
            bridge_armed_ = false;
        }
        const auto final_detail = locked
            ? detail + "; trajectory_bridge_locked"
            : detail + "; trajectory_bridge_lock_request_failed";
        publish("ERROR", final_detail, false, false);
        RCLCPP_ERROR(
            node_->get_logger(), "STARTUP_SAFE_PARK ERROR: %s",
            final_detail.c_str());
        return false;
    }

    bool waitForCameraCollision()
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(dependency_timeout_seconds_);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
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

    bool waitForCurrentJoints(std::vector<double>& values)
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(dependency_timeout_seconds_);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            values = arm_.getCurrentJointValues();
            if (values.size() == safe_park_joints_.size() &&
                finiteVector(values))
            {
                return true;
            }
            std::this_thread::sleep_for(100ms);
        }
        return false;
    }

    bool nearSafePark(const std::vector<double>& current) const
    {
        if (current.size() != safe_park_joints_.size())
        {
            return false;
        }
        for (std::size_t index = 0; index < current.size(); ++index)
        {
            if (!std::isfinite(current[index]) ||
                std::abs(current[index] - safe_park_joints_[index]) >
                    safe_park_tolerance_)
            {
                return false;
            }
        }
        return true;
    }

    bool waitUntilSafePark()
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(verification_timeout_seconds_);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            if (nearSafePark(arm_.getCurrentJointValues()))
            {
                return true;
            }
            std::this_thread::sleep_for(100ms);
        }
        return false;
    }

    bool enableArm()
    {
        const auto timeout = std::chrono::duration<double>(
            dependency_timeout_seconds_);
        if (!enable_client_->wait_for_service(timeout))
        {
            return false;
        }
        auto request = std::make_shared<piper_msgs::srv::Enable::Request>();
        request->enable_request = true;
        auto future = enable_client_->async_send_request(request);
        if (future.wait_for(timeout) != std::future_status::ready)
        {
            return false;
        }
        try
        {
            const auto response = future.get();
            return response && response->enable_response;
        }
        catch (const std::exception&)
        {
            return false;
        }
    }

    bool setBridgeEnabled(bool enabled, double timeout_seconds)
    {
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(timeout_seconds);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            if (!bridge_client_->wait_for_service(500ms))
            {
                continue;
            }
            auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
            request->data = enabled;
            auto future = bridge_client_->async_send_request(request);
            if (future.wait_for(2s) != std::future_status::ready)
            {
                continue;
            }
            try
            {
                const auto response = future.get();
                if (response && response->success)
                {
                    return true;
                }
            }
            catch (const std::exception&)
            {
            }
            std::this_thread::sleep_for(250ms);
        }
        return false;
    }

    rclcpp::Node::SharedPtr node_;
    MoveGroupInterface& arm_;
    PlanningSceneInterface& scene_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Client<piper_msgs::srv::Enable>::SharedPtr enable_client_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr bridge_client_;
    std::string status_topic_;
    std::string enable_service_;
    std::string bridge_enable_service_;
    std::string camera_collision_object_id_;
    std::vector<double> safe_park_joints_;
    double safe_park_tolerance_ = 0.05;
    double planning_time_ = 10.0;
    int planning_attempts_ = 10;
    double velocity_scaling_factor_ = 0.03;
    double acceleration_scaling_factor_ = 0.005;
    double dependency_timeout_seconds_ = 30.0;
    double verification_timeout_seconds_ = 8.0;
    bool bridge_armed_ = false;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "piper_startup_safe_park",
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
        StartupSafePark startup(node, arm, scene);
        return_code = startup.run() ? 0 : 1;
        while (rclcpp::ok())
        {
            std::this_thread::sleep_for(200ms);
        }
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(node->get_logger(), "%s", error.what());
        return_code = 1;
        rclcpp::shutdown();
    }
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    if (spin_thread.joinable())
    {
        spin_thread.join();
    }
    return return_code;
}
