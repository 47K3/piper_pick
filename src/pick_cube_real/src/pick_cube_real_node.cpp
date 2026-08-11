#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;
using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

namespace
{
constexpr const char* kFrame = "base_link";
constexpr const char* kTcp = "tcp_link";
constexpr const char* kCartonId = "real_carton";
constexpr const char* kTableLeftId = "real_workbench_left";
constexpr const char* kTableRightId = "real_workbench_right";
constexpr const char* kTableRearId = "real_workbench_rear";
constexpr const char* kTableFrontId = "real_workbench_front";

struct Size3
{
    double x;
    double y;
    double z;
};

struct Bounds
{
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double min_z;
    double max_z;
    double maximum_radius;
};

geometry_msgs::msg::Pose makePose(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    tf2::Quaternion quaternion;
    quaternion.setRPY(roll, pitch, yaw);
    quaternion.normalize();
    pose.orientation = tf2::toMsg(quaternion);
    return pose;
}

bool finitePose(const geometry_msgs::msg::Pose& pose)
{
    return std::isfinite(pose.position.x) &&
        std::isfinite(pose.position.y) &&
        std::isfinite(pose.position.z) &&
        std::isfinite(pose.orientation.x) &&
        std::isfinite(pose.orientation.y) &&
        std::isfinite(pose.orientation.z) &&
        std::isfinite(pose.orientation.w);
}

bool withinBounds(
    const geometry_msgs::msg::Pose& pose,
    const Bounds& bounds)
{
    return finitePose(pose) &&
        pose.position.x >= bounds.min_x &&
        pose.position.x <= bounds.max_x &&
        pose.position.y >= bounds.min_y &&
        pose.position.y <= bounds.max_y &&
        pose.position.z >= bounds.min_z &&
        pose.position.z <= bounds.max_z &&
        std::hypot(pose.position.x, pose.position.y) <=
            bounds.maximum_radius;
}

moveit_msgs::msg::CollisionObject makeBox(
    const std::string& id,
    double x,
    double y,
    double z,
    const Size3& size)
{
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = kFrame;
    object.id = id;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {size.x, size.y, size.z};

    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.w = 1.0;

    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(pose);
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    return object;
}

bool setGripperPosition(
    MoveGroupInterface& gripper,
    double half_width,
    double velocity_scale,
    double acceleration_scale)
{
    gripper.stop();
    gripper.clearPoseTargets();
    gripper.setStartStateToCurrentState();
    gripper.setMaxVelocityScalingFactor(velocity_scale);
    gripper.setMaxAccelerationScalingFactor(acceleration_scale);
    if (!gripper.setJointValueTarget(
            std::map<std::string, double>{{"joint7", half_width}}))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_cube_real"),
            "Invalid gripper half-width %.4f m.",
            half_width);
        return false;
    }

    MoveGroupInterface::Plan plan;
    if (gripper.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        return false;
    }
    const bool success =
        gripper.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    gripper.stop();
    return success;
}

bool planPose(
    MoveGroupInterface& arm,
    const geometry_msgs::msg::Pose& target,
    const std::string& label,
    bool execute)
{
    arm.stop();
    arm.clearPoseTargets();
    arm.setStartStateToCurrentState();
    arm.setPoseTarget(target, kTcp);

    MoveGroupInterface::Plan plan;
    const bool planned =
        arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    arm.clearPoseTargets();
    if (!planned)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_cube_real"),
            "%s: MoveIt planning failed.",
            label.c_str());
        return false;
    }
    RCLCPP_INFO(
        rclcpp::get_logger("pick_cube_real"),
        "%s: plan PASS%s.",
        label.c_str(),
        execute ? "; executing on physical arm" : " (no execution)");
    if (!execute)
    {
        return true;
    }
    const bool success =
        arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    arm.stop();
    return success;
}

void slowTrajectory(
    moveit_msgs::msg::RobotTrajectory& trajectory,
    double velocity_scale,
    double acceleration_scale)
{
    const double time_stretch = std::max(
        1.0 / velocity_scale,
        1.0 / std::sqrt(acceleration_scale));
    const double effective_velocity = 1.0 / time_stretch;
    const double effective_acceleration =
        effective_velocity * effective_velocity;

    for (auto& point : trajectory.joint_trajectory.points)
    {
        const double seconds =
            static_cast<double>(point.time_from_start.sec) +
            static_cast<double>(point.time_from_start.nanosec) * 1.0e-9;
        const auto nanoseconds = static_cast<std::int64_t>(std::llround(
            seconds * time_stretch * 1.0e9));
        point.time_from_start.sec = static_cast<std::int32_t>(
            nanoseconds / 1000000000LL);
        point.time_from_start.nanosec = static_cast<std::uint32_t>(
            nanoseconds % 1000000000LL);
        for (double& velocity : point.velocities)
        {
            velocity *= effective_velocity;
        }
        for (double& acceleration : point.accelerations)
        {
            acceleration *= effective_acceleration;
        }
    }
}

moveit_msgs::msg::RobotTrajectory reverseTrajectory(
    const moveit_msgs::msg::RobotTrajectory& input)
{
    moveit_msgs::msg::RobotTrajectory reversed;
    reversed.joint_trajectory.header = input.joint_trajectory.header;
    reversed.joint_trajectory.joint_names =
        input.joint_trajectory.joint_names;
    if (input.joint_trajectory.points.empty())
    {
        return reversed;
    }

    const auto& last_time =
        input.joint_trajectory.points.back().time_from_start;
    const std::int64_t total_nanoseconds =
        static_cast<std::int64_t>(last_time.sec) * 1000000000LL +
        static_cast<std::int64_t>(last_time.nanosec);
    reversed.joint_trajectory.points.reserve(
        input.joint_trajectory.points.size());

    for (auto iterator = input.joint_trajectory.points.rbegin();
         iterator != input.joint_trajectory.points.rend();
         ++iterator)
    {
        auto point = *iterator;
        const std::int64_t old_nanoseconds =
            static_cast<std::int64_t>(point.time_from_start.sec) *
                1000000000LL +
            static_cast<std::int64_t>(point.time_from_start.nanosec);
        const std::int64_t new_nanoseconds =
            total_nanoseconds - old_nanoseconds;
        point.time_from_start.sec = static_cast<std::int32_t>(
            new_nanoseconds / 1000000000LL);
        point.time_from_start.nanosec = static_cast<std::uint32_t>(
            new_nanoseconds % 1000000000LL);
        for (double& velocity : point.velocities)
        {
            velocity = -velocity;
        }
        reversed.joint_trajectory.points.push_back(point);
    }
    return reversed;
}

bool planAndExecuteTransfer(
    MoveGroupInterface& arm,
    const geometry_msgs::msg::Pose& target,
    moveit_msgs::msg::RobotTrajectory& executed_trajectory)
{
    arm.stop();
    arm.clearPoseTargets();
    arm.setStartStateToCurrentState();
    arm.setPoseTarget(target, kTcp);
    MoveGroupInterface::Plan plan;
    if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        arm.clearPoseTargets();
        return false;
    }
    arm.clearPoseTargets();
    if (arm.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        arm.stop();
        return false;
    }
    arm.stop();
    executed_trajectory = plan.trajectory_;
    return !executed_trajectory.joint_trajectory.points.empty();
}

bool executeStoredTrajectory(
    MoveGroupInterface& arm,
    const moveit_msgs::msg::RobotTrajectory& trajectory,
    const std::string& label)
{
    if (trajectory.joint_trajectory.points.size() < 2)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_cube_real"),
            "%s has fewer than two trajectory points.",
            label.c_str());
        return false;
    }
    RCLCPP_INFO(
        rclcpp::get_logger("pick_cube_real"),
        "%s: executing %zu stored points without replanning.",
        label.c_str(),
        trajectory.joint_trajectory.points.size());
    const bool success =
        arm.execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
    arm.stop();
    return success;
}

bool moveCartesian(
    MoveGroupInterface& arm,
    const geometry_msgs::msg::Pose& target,
    const std::string& label,
    double step,
    double minimum_fraction,
    double velocity_scale,
    double acceleration_scale,
    moveit_msgs::msg::RobotTrajectory* executed_trajectory = nullptr)
{
    arm.stop();
    arm.clearPoseTargets();
    arm.setStartStateToCurrentState();

    moveit_msgs::msg::RobotTrajectory trajectory;
    moveit_msgs::msg::MoveItErrorCodes error_code;
    const double fraction = arm.computeCartesianPath(
        std::vector<geometry_msgs::msg::Pose>{target},
        step,
        0.0,
        trajectory,
        true,
        &error_code);

    RCLCPP_INFO(
        rclcpp::get_logger("pick_cube_real"),
        "%s: Cartesian fraction %.1f%% (code=%d).",
        label.c_str(),
        fraction * 100.0,
        error_code.val);
    if (fraction < minimum_fraction ||
        trajectory.joint_trajectory.points.empty())
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_cube_real"),
            "%s rejected; no partial trajectory will execute.",
            label.c_str());
        return false;
    }

    slowTrajectory(
        trajectory,
        velocity_scale,
        acceleration_scale);
    const bool success =
        arm.execute(trajectory) == moveit::core::MoveItErrorCode::SUCCESS;
    arm.stop();
    if (success && executed_trajectory != nullptr)
    {
        *executed_trajectory = trajectory;
    }
    return success;
}

bool moveNamedTarget(
    MoveGroupInterface& arm,
    const std::string& target_name)
{
    arm.stop();
    arm.clearPoseTargets();
    arm.setStartStateToCurrentState();
    if (!arm.setNamedTarget(target_name))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_cube_real"),
            "Named target '%s' does not exist.",
            target_name.c_str());
        return false;
    }
    MoveGroupInterface::Plan plan;
    if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    {
        return false;
    }
    const bool success =
        arm.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
    arm.stop();
    return success;
}

bool callTrigger(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
    const std::string& description)
{
    if (!client->wait_for_service(3s))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "%s service unavailable.",
            description.c_str());
        return false;
    }
    auto future = client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    if (future.wait_for(3s) != std::future_status::ready)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "%s service timed out.",
            description.c_str());
        return false;
    }
    const auto response = future.get();
    if (!response->success)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "%s failed: %s",
            description.c_str(),
            response->message.c_str());
    }
    return response->success;
}

bool refreshBridgeStatus(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr& client)
{
    if (!client->wait_for_service(3s))
    {
        RCLCPP_ERROR(node->get_logger(), "Trajectory bridge service unavailable.");
        return false;
    }
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = true;
    auto future = client->async_send_request(request);
    if (future.wait_for(3s) != std::future_status::ready)
    {
        return false;
    }
    const auto response = future.get();
    if (!response->success)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Bridge is not armed: %s",
            response->message.c_str());
    }
    return response->success;
}

bool attachCarton(
    moveit::planning_interface::PlanningSceneInterface& scene,
    double center_x,
    double center_y,
    double center_z,
    const Size3& size)
{
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name = kTcp;
    attached.object = makeBox(
        kCartonId,
        center_x,
        center_y,
        center_z,
        size);
    attached.touch_links = {
        "tcp_link", "gripper_base", "link6", "link7", "link8"
    };
    return scene.applyAttachedCollisionObject(attached);
}

void logPose(
    const rclcpp::Logger& logger,
    const std::string& name,
    const geometry_msgs::msg::Pose& pose)
{
    RCLCPP_INFO(
        logger,
        "%s TCP base_link=(%.4f, %.4f, %.4f), q=(%.4f, %.4f, %.4f, %.4f)",
        name.c_str(),
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w);
}
}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("pick_cube_real_node");

    const bool measurements_confirmed =
        node->declare_parameter<bool>("measurements_confirmed", false);
    const std::string stage =
        node->declare_parameter<std::string>("stage", "preview");
    const bool execute_motion =
        node->declare_parameter<bool>("execute_motion", false);

    const double box_x = node->declare_parameter<double>("box_x", 0.0);
    const double box_y = node->declare_parameter<double>("box_y", -0.39);
    const double pickup_surface_z =
        node->declare_parameter<double>("pickup_surface_z", 0.0);
    const Size3 box_size{
        node->declare_parameter<double>("box_size_x", 0.074),
        node->declare_parameter<double>("box_size_y", 0.110),
        node->declare_parameter<double>("box_size_z", 0.140)};
    const double box_mass =
        node->declare_parameter<double>("box_mass_kg", 0.10);

    const double box_grasp_width =
        node->declare_parameter<double>("box_grasp_width", 0.074);
    const double physical_gripper_opening =
        node->declare_parameter<double>("physical_gripper_max_opening", 0.080);
    const double gripper_open =
        node->declare_parameter<double>("gripper_open_half_width", 0.040);
    const double insertion_clearance =
        node->declare_parameter<double>("minimum_insertion_clearance", 0.005);
    const bool flexible_carton_tight_fit =
        node->declare_parameter<bool>("flexible_carton_tight_fit", false);
    const double grip_compression =
        node->declare_parameter<double>("grip_compression", 0.001);
    const bool gripper_calibration_confirmed = node->declare_parameter<bool>(
        "gripper_gap_calibration_confirmed", false);
    const bool grasp_test_completed =
        node->declare_parameter<bool>("grasp_test_completed", false);
    const bool pick_test_completed =
        node->declare_parameter<bool>("pick_test_completed", false);
    const double calibration_half_width_1 = node->declare_parameter<double>(
        "gripper_calibration_half_width_1", 0.020);
    const double calibration_gap_1 = node->declare_parameter<double>(
        "gripper_calibration_measured_gap_1", 0.040);
    const double calibration_half_width_2 = node->declare_parameter<double>(
        "gripper_calibration_half_width_2", 0.040);
    const double calibration_gap_2 = node->declare_parameter<double>(
        "gripper_calibration_measured_gap_2", 0.080);
    const double gap_calibration_slope =
        (calibration_gap_2 - calibration_gap_1) /
        (calibration_half_width_2 - calibration_half_width_1);
    const double gap_calibration_offset =
        calibration_gap_1 -
        gap_calibration_slope * calibration_half_width_1;
    const double commanded_hold_gap =
        box_grasp_width - 2.0 * grip_compression;
    const double gripper_hold =
        (commanded_hold_gap - gap_calibration_offset) /
        gap_calibration_slope;
    const double calibrated_open_gap =
        gap_calibration_offset + gap_calibration_slope * gripper_open;
    const double gripper_effort =
        node->declare_parameter<double>("gripper_effort", 0.5);
    const bool force_limited_grasp =
        node->declare_parameter<bool>("force_limited_grasp", true);
    const double force_close_target_half_width =
        node->declare_parameter<double>(
            "force_close_target_half_width", 0.0);
    const double grasp_close_target =
        force_limited_grasp ? force_close_target_half_width : gripper_hold;
    const double grasp_wait =
        node->declare_parameter<double>("grasp_wait_seconds", 2.0);
    const double gripper_feedback_timeout = node->declare_parameter<double>(
        "gripper_feedback_timeout", 0.5);
    const double minimum_contact_stall_gap = node->declare_parameter<double>(
        "minimum_contact_stall_gap", 0.0005);
    const double minimum_force_contact_stall_half_width =
        node->declare_parameter<double>(
            "minimum_force_contact_stall_half_width", 0.005);
    const double minimum_force_close_travel_half_width =
        node->declare_parameter<double>(
            "minimum_force_close_travel_half_width", 0.0005);
    const double maximum_contact_compression =
        node->declare_parameter<double>(
            "maximum_contact_compression", 0.006);
    const double maximum_contact_gap_above_width =
        node->declare_parameter<double>(
            "maximum_contact_gap_above_width", 0.002);
    const double contact_settle_sample_seconds =
        node->declare_parameter<double>(
            "contact_settle_sample_seconds", 0.5);
    const double maximum_contact_settle_motion =
        node->declare_parameter<double>(
            "maximum_contact_settle_motion", 0.0005);

    geometry_msgs::msg::Pose grasp_pose = makePose(
        node->declare_parameter<double>("grasp_x", 0.0),
        node->declare_parameter<double>("grasp_y", -0.39),
        node->declare_parameter<double>("grasp_z", 0.12),
        node->declare_parameter<double>("grasp_roll", -3.14159265359),
        node->declare_parameter<double>("grasp_pitch", 0.26179938780),
        node->declare_parameter<double>("grasp_yaw", 1.57079632679));

    const double place_roll =
        node->declare_parameter<double>("place_roll", -3.14159265359);
    const double place_pitch =
        node->declare_parameter<double>("place_pitch", 0.26179938780);
    const double place_yaw =
        node->declare_parameter<double>("place_yaw", 3.14159265359);

    geometry_msgs::msg::Pose pregrasp_pose = grasp_pose;
    pregrasp_pose.position.x +=
        node->declare_parameter<double>("approach_offset_x", 0.0);
    pregrasp_pose.position.y +=
        node->declare_parameter<double>("approach_offset_y", 0.0);
    pregrasp_pose.position.z +=
        node->declare_parameter<double>("approach_offset_z", 0.04);
    const double lift_distance =
        node->declare_parameter<double>("pick_lift_distance", 0.04);

    const double place_x =
        node->declare_parameter<double>("place_x", 0.35);
    const double place_y =
        node->declare_parameter<double>("place_y", 0.0);
    const double place_surface_z =
        node->declare_parameter<double>("place_surface_z", 0.0);
    const double release_clearance =
        node->declare_parameter<double>("release_clearance", 0.03);
    const double transport_extra_clearance =
        node->declare_parameter<double>("transport_extra_clearance", 0.03);
    const double release_settle =
        node->declare_parameter<double>("release_settle_seconds", 1.0);

    const double table_x =
        node->declare_parameter<double>("table_x", 0.10);
    const double table_y =
        node->declare_parameter<double>("table_y", -0.05);
    const Size3 table_size{
        node->declare_parameter<double>("table_size_x", 1.20),
        node->declare_parameter<double>("table_size_y", 1.10),
        node->declare_parameter<double>("table_thickness", 0.05)};
    const double collision_gap =
        node->declare_parameter<double>("collision_surface_gap", 0.005);
    const double base_cutout_half_size =
        node->declare_parameter<double>("base_cutout_half_size", 0.16);

    const Bounds bounds{
        node->declare_parameter<double>("workspace_min_x", -0.50),
        node->declare_parameter<double>("workspace_max_x", 0.60),
        node->declare_parameter<double>("workspace_min_y", -0.50),
        node->declare_parameter<double>("workspace_max_y", 0.50),
        node->declare_parameter<double>("workspace_min_z", 0.02),
        node->declare_parameter<double>("workspace_max_z", 0.65),
        node->declare_parameter<double>("maximum_reach_radius", 0.58)};

    const double arm_velocity =
        node->declare_parameter<double>("arm_velocity_scale", 0.02);
    const double arm_acceleration =
        node->declare_parameter<double>("arm_acceleration_scale", 0.002);
    const double cartesian_step =
        node->declare_parameter<double>("cartesian_step", 0.005);
    const double minimum_fraction =
        node->declare_parameter<double>("minimum_cartesian_fraction", 0.98);
    const bool return_to_safe_park =
        node->declare_parameter<bool>("return_to_safe_park", true);
    const std::string safe_park_target =
        node->declare_parameter<std::string>(
            "safe_park_named_target", "safe_park");

    const double carton_center_z = pickup_surface_z + box_size.z / 2.0;
    const double offset_x = grasp_pose.position.x - box_x;
    const double offset_y = grasp_pose.position.y - box_y;
    const double offset_z = grasp_pose.position.z - carton_center_z;

    geometry_msgs::msg::Pose release_pose = grasp_pose;
    release_pose.position.x = place_x + offset_x;
    release_pose.position.y = place_y + offset_y;
    release_pose.position.z =
        place_surface_z + release_clearance + box_size.z / 2.0 + offset_z;
    release_pose.orientation = makePose(
        0.0, 0.0, 0.0, place_roll, place_pitch, place_yaw).orientation;

    geometry_msgs::msg::Pose pick_high_pose = grasp_pose;
    pick_high_pose.position.z = grasp_pose.position.z + lift_distance;
    geometry_msgs::msg::Pose place_high_pose = release_pose;
    place_high_pose.position.z =
        release_pose.position.z + transport_extra_clearance;

    const std::vector<std::pair<std::string, geometry_msgs::msg::Pose>> poses{
        {"pregrasp", pregrasp_pose},
        {"grasp", grasp_pose},
        {"pick_high", pick_high_pose},
        {"place_high", place_high_pose},
        {"release", release_pose}};

    bool parameters_valid =
        (stage == "preview" || stage == "grasp_test" ||
         stage == "pick_test" || stage == "full") &&
        (!execute_motion || measurements_confirmed) &&
        (!execute_motion || gripper_calibration_confirmed) &&
        (stage == "preview" || stage == "grasp_test" ||
         grasp_test_completed) &&
        (stage != "full" || pick_test_completed) &&
        box_size.x > 0.0 && box_size.y > 0.0 && box_size.z > 0.0 &&
        table_size.x > 0.0 && table_size.y > 0.0 && table_size.z > 0.0 &&
        base_cutout_half_size >= 0.12 && base_cutout_half_size <= 0.25 &&
        box_mass > 0.0 && box_mass <= 0.30 &&
        box_grasp_width > 0.0 &&
        physical_gripper_opening > 0.0 &&
        physical_gripper_opening <= 0.080 &&
        insertion_clearance >= 0.0 && insertion_clearance <= 0.005 &&
        (insertion_clearance >= 0.003 || flexible_carton_tight_fit) &&
        std::abs(box_grasp_width - box_size.x) <= 0.005 &&
        gripper_open > 0.0 && gripper_open <= 0.040 &&
        2.0 * gripper_open <= physical_gripper_opening + 1.0e-9 &&
        calibration_half_width_1 >= 0.0 &&
        calibration_half_width_1 < calibration_half_width_2 &&
        calibration_half_width_2 <= 0.040 &&
        calibration_gap_1 >= 0.0 && calibration_gap_1 < calibration_gap_2 &&
        calibration_gap_2 <= 0.120 &&
        std::isfinite(gap_calibration_slope) &&
        gap_calibration_slope >= 0.5 && gap_calibration_slope <= 4.0 &&
        std::isfinite(gap_calibration_offset) &&
        std::isfinite(calibrated_open_gap) &&
        box_grasp_width + insertion_clearance <= calibrated_open_gap &&
        grip_compression >= 0.0005 && grip_compression <= 0.003 &&
        commanded_hold_gap > 0.0 &&
        std::isfinite(gripper_hold) &&
        gripper_hold >= 0.0 && gripper_hold < gripper_open &&
        std::isfinite(grasp_close_target) &&
        grasp_close_target >= 0.0 &&
        grasp_close_target < gripper_open &&
        (!force_limited_grasp ||
            grasp_close_target + 0.005 <= gripper_hold) &&
        gripper_effort >= 0.5 && gripper_effort <= 3.0 &&
        grasp_wait >= 0.0 && lift_distance >= 0.04 &&
        gripper_feedback_timeout > 0.0 && gripper_feedback_timeout <= 2.0 &&
        minimum_contact_stall_gap >= 0.0002 &&
        minimum_contact_stall_gap <= 0.003 &&
        minimum_force_contact_stall_half_width >= 0.002 &&
        minimum_force_contact_stall_half_width <= 0.020 &&
        minimum_force_close_travel_half_width >= 0.0002 &&
        minimum_force_close_travel_half_width <= 0.003 &&
        maximum_contact_compression >= 0.001 &&
        maximum_contact_compression <= 0.010 &&
        maximum_contact_gap_above_width >= 0.0 &&
        maximum_contact_gap_above_width <= 0.005 &&
        contact_settle_sample_seconds >= 0.2 &&
        contact_settle_sample_seconds <= 2.0 &&
        maximum_contact_settle_motion >= 0.0001 &&
        maximum_contact_settle_motion <= 0.002 &&
        release_clearance >= 0.01 &&
        transport_extra_clearance >= 0.03 &&
        place_x >= 0.15 &&
        std::abs(place_surface_z - pickup_surface_z) <= 0.02 &&
        bounds.min_x < bounds.max_x &&
        bounds.min_y < bounds.max_y &&
        bounds.min_z < bounds.max_z &&
        arm_velocity > 0.0 && arm_velocity <= 0.03 &&
        arm_acceleration > 0.0 && arm_acceleration <= 0.005 &&
        cartesian_step > 0.0 && cartesian_step <= 0.01 &&
        minimum_fraction >= 0.95 && minimum_fraction <= 1.0 &&
        (!flexible_carton_tight_fit ||
            (gripper_effort <= 0.8 && grip_compression <= 0.0015 &&
             arm_velocity <= 0.02 && cartesian_step <= 0.005)) &&
        std::abs(pregrasp_pose.position.x - grasp_pose.position.x) < 1.0e-6 &&
        std::abs(pregrasp_pose.position.y - grasp_pose.position.y) < 1.0e-6 &&
        pregrasp_pose.position.z - grasp_pose.position.z >= 0.04 &&
        pregrasp_pose.position.z - grasp_pose.position.z <= 0.10 &&
        pickup_surface_z + box_size.z - grasp_pose.position.z >= 0.01 &&
        pickup_surface_z + box_size.z - grasp_pose.position.z <= 0.05;

    tf2::Quaternion grasp_quaternion;
    tf2::fromMsg(grasp_pose.orientation, grasp_quaternion);
    const tf2::Vector3 tool_axis = tf2::quatRotate(
        grasp_quaternion,
        tf2::Vector3(0.0, 0.0, 1.0));
    const tf2::Vector3 finger_axis = tf2::quatRotate(
        grasp_quaternion,
        tf2::Vector3(0.0, 1.0, 0.0));
    tf2::Quaternion place_quaternion;
    tf2::fromMsg(release_pose.orientation, place_quaternion);
    const tf2::Vector3 place_tool_axis = tf2::quatRotate(
        place_quaternion,
        tf2::Vector3(0.0, 0.0, 1.0));
    const tf2::Vector3 place_finger_axis = tf2::quatRotate(
        place_quaternion,
        tf2::Vector3(0.0, 1.0, 0.0));
    constexpr double pi = 3.14159265358979323846;
    const double tilt_from_down_degrees =
        std::acos(std::clamp(-tool_axis.z(), -1.0, 1.0)) * 180.0 / pi;
    const double place_tilt_from_down_degrees =
        std::acos(std::clamp(-place_tool_axis.z(), -1.0, 1.0)) * 180.0 / pi;
    parameters_valid = parameters_valid &&
        tilt_from_down_degrees <= 35.0 &&
        std::abs(finger_axis.z()) <= 0.10 &&
        place_tilt_from_down_degrees <= 35.0 &&
        std::abs(place_finger_axis.z()) <= 0.10;
    RCLCPP_INFO(
        node->get_logger(),
        "Top-down geometry: grasp/place tilt from world -Z=%.1f/%.1f deg, "
        "finger-axis vertical component=%.3f/%.3f, grasp width=%.3f m, "
        "calibrated open gap=%.3f m, hold target gap=%.3f m "
        "(joint7=%.4f m).",
        tilt_from_down_degrees,
        place_tilt_from_down_degrees,
        finger_axis.z(),
        place_finger_axis.z(),
        box_grasp_width,
        calibrated_open_gap,
        commanded_hold_gap,
        gripper_hold);
    if (force_limited_grasp)
    {
        RCLCPP_WARN(
            node->get_logger(),
            "LOW-FORCE CONTACT MODE: joint7 closes toward %.4f m at effort "
            "%.2f; carton contact must stall near %.1f mm before any lift.",
            grasp_close_target,
            gripper_effort,
            box_grasp_width * 1000.0);
    }
    if (insertion_clearance < 0.003)
    {
        RCLCPP_WARN(
            node->get_logger(),
            "FLEXIBLE CARTON TIGHT-FIT MODE: insertion clearance is %.1f mm; "
            "use only an empty undamaged carton and complete pick_test first.",
            insertion_clearance * 1000.0);
    }
    for (const auto& named_pose : poses)
    {
        parameters_valid = parameters_valid &&
            withinBounds(named_pose.second, bounds);
        logPose(node->get_logger(), named_pose.first, named_pose.second);
    }

    if (!parameters_valid)
    {
        RCLCPP_FATAL(
            node->get_logger(),
            "Parameter guard failed. Run check_config.py and do not move the arm.");
        rclcpp::shutdown();
        return 2;
    }
    if (execute_motion && stage == "preview")
    {
        RCLCPP_FATAL(node->get_logger(), "preview must never execute motion.");
        rclcpp::shutdown();
        return 2;
    }

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });

    auto finish = [&](int code)
    {
        executor.cancel();
        if (spin_thread.joinable())
        {
            spin_thread.join();
        }
        rclcpp::shutdown();
        return code;
    };

    MoveGroupInterface arm(node, "arm");
    MoveGroupInterface gripper(node, "gripper");
    moveit::planning_interface::PlanningSceneInterface scene;
    arm.setPoseReferenceFrame(kFrame);
    arm.setEndEffectorLink(kTcp);
    arm.setWorkspace(
        bounds.min_x, bounds.min_y, bounds.min_z,
        bounds.max_x, bounds.max_y, bounds.max_z);
    arm.setPlanningTime(10.0);
    arm.setNumPlanningAttempts(20);
    arm.setMaxVelocityScalingFactor(arm_velocity);
    arm.setMaxAccelerationScalingFactor(arm_acceleration);
    arm.setGoalPositionTolerance(0.008);
    arm.setGoalOrientationTolerance(0.08);
    gripper.setPlanningTime(5.0);

    arm.detachObject(kCartonId);
    scene.removeCollisionObjects({
        kCartonId,
        kTableLeftId,
        kTableRightId,
        kTableRearId,
        kTableFrontId});

    const double table_min_x = table_x - table_size.x / 2.0;
    const double table_max_x = table_x + table_size.x / 2.0;
    const double table_min_y = table_y - table_size.y / 2.0;
    const double table_max_y = table_y + table_size.y / 2.0;
    const double table_z =
        pickup_surface_z - collision_gap - table_size.z / 2.0;
    const double left_width = -base_cutout_half_size - table_min_x;
    const double right_width = table_max_x - base_cutout_half_size;
    const double rear_depth = -base_cutout_half_size - table_min_y;
    const double front_depth = table_max_y - base_cutout_half_size;
    if (left_width <= 0.0 || right_width <= 0.0 ||
        rear_depth <= 0.0 || front_depth <= 0.0)
    {
        RCLCPP_FATAL(
            node->get_logger(),
            "Workbench does not surround the configured base cutout.");
        return finish(2);
    }

    const auto table_left = makeBox(
        kTableLeftId,
        table_min_x + left_width / 2.0,
        table_y,
        table_z,
        Size3{left_width, table_size.y, table_size.z});
    const auto table_right = makeBox(
        kTableRightId,
        base_cutout_half_size + right_width / 2.0,
        table_y,
        table_z,
        Size3{right_width, table_size.y, table_size.z});
    const auto table_rear = makeBox(
        kTableRearId,
        0.0,
        table_min_y + rear_depth / 2.0,
        table_z,
        Size3{2.0 * base_cutout_half_size, rear_depth, table_size.z});
    const auto table_front = makeBox(
        kTableFrontId,
        0.0,
        base_cutout_half_size + front_depth / 2.0,
        table_z,
        Size3{2.0 * base_cutout_half_size, front_depth, table_size.z});
    const auto pickup_carton = makeBox(
        kCartonId,
        box_x,
        box_y,
        carton_center_z,
        box_size);
    if (!scene.applyCollisionObjects({
            table_left,
            table_right,
            table_rear,
            table_front,
            pickup_carton}))
    {
        RCLCPP_FATAL(node->get_logger(), "Failed to apply real scene geometry.");
        return finish(1);
    }
    std::this_thread::sleep_for(500ms);

    if (!execute_motion)
    {
        RCLCPP_WARN(
            node->get_logger(),
            "PREVIEW ONLY: bridge may remain locked; no execute() call is made.");
        bool all_planned = planPose(arm, pregrasp_pose, "preview pregrasp", false);
        scene.removeCollisionObjects({kCartonId});
        std::this_thread::sleep_for(300ms);
        for (std::size_t index = 1; index < poses.size(); ++index)
        {
            all_planned = planPose(
                arm,
                poses[index].second,
                "preview " + poses[index].first,
                false) && all_planned;
        }
        scene.applyCollisionObjects({pickup_carton});
        RCLCPP_INFO(
            node->get_logger(),
            "Preview finished: %s. No physical trajectory was executed.",
            all_planned ? "all individual pose plans passed" : "one or more plans failed");
        return finish(all_planned ? 0 : 1);
    }

    std::atomic<bool> hold_status{false};
    std::atomic<double> gripper_feedback_half_width{
        std::numeric_limits<double>::quiet_NaN()};
    std::atomic<std::int64_t> gripper_feedback_monotonic_ns{0};
    auto gripper_feedback_subscription =
        node->create_subscription<sensor_msgs::msg::JointState>(
            "/joint_states",
            50,
            [&gripper_feedback_half_width,
             &gripper_feedback_monotonic_ns](
                const sensor_msgs::msg::JointState::SharedPtr message)
            {
                const auto iterator = std::find(
                    message->name.begin(), message->name.end(), "joint7");
                if (iterator == message->name.end())
                {
                    return;
                }
                const auto index = static_cast<std::size_t>(
                    std::distance(message->name.begin(), iterator));
                if (index >= message->position.size() ||
                    !std::isfinite(message->position[index]))
                {
                    return;
                }
                gripper_feedback_half_width.store(message->position[index]);
                const auto now = std::chrono::steady_clock::now();
                gripper_feedback_monotonic_ns.store(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(
                        now.time_since_epoch()).count());
            });
    auto status_subscription = node->create_subscription<std_msgs::msg::String>(
        "/piper_real_trajectory_bridge/status",
        rclcpp::QoS(1).reliable().transient_local(),
        [&hold_status](const std_msgs::msg::String::SharedPtr message)
        {
            hold_status.store(
                message->data.find("\"gripper_hold_enabled\": true") !=
                std::string::npos);
        });
    auto hold_publisher = node->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/piper_real_trajectory_bridge/gripper_hold_command", 10);
    auto release_hold_client = node->create_client<std_srvs::srv::Trigger>(
        "/piper_real_trajectory_bridge/release_gripper_hold");
    auto bridge_enable_client = node->create_client<std_srvs::srv::SetBool>(
        "/piper_real_trajectory_bridge/set_execution_enabled");

    bool hold_active = false;
    moveit_msgs::msg::RobotTrajectory forward_approach_trajectory;
    moveit_msgs::msg::RobotTrajectory forward_lift_trajectory;
    moveit_msgs::msg::RobotTrajectory forward_transfer_trajectory;
    moveit_msgs::msg::RobotTrajectory forward_release_descent_trajectory;
    auto fail = [&](const std::string& reason)
    {
        RCLCPP_ERROR(node->get_logger(), "%s", reason.c_str());
        if (hold_active)
        {
            RCLCPP_FATAL(
                node->get_logger(),
                "GRIPPER HOLD REMAINS LATCHED. Support the carton externally, "
                "then follow README_ZH.md recovery; do not power off a suspended load.");
        }
        return finish(1);
    };

    auto releaseAndRetreatWithoutLift = [&]()
    {
        if (!callTrigger(node, release_hold_client, "release gripper hold"))
        {
            return false;
        }
        hold_active = false;
        if (!setGripperPosition(gripper, gripper_open, 0.02, 0.002))
        {
            return false;
        }
        if (!scene.applyCollisionObjects({pickup_carton}))
        {
            return false;
        }
        std::this_thread::sleep_for(300ms);
        const auto reverse_approach =
            reverseTrajectory(forward_approach_trajectory);
        return executeStoredTrajectory(
            arm,
            reverse_approach,
            "grasp-only exact inverse retreat");
    };

    RCLCPP_WARN(node->get_logger(), "1/10 Opening gripper on physical robot.");
    if (!setGripperPosition(gripper, gripper_open, 0.02, 0.002))
    {
        return fail("Failed to open gripper; bridge may be locked.");
    }
    if (!planPose(arm, pregrasp_pose, "2/10 move to pregrasp", true))
    {
        return fail("Failed to reach pregrasp.");
    }

    scene.removeCollisionObjects({kCartonId});
    std::this_thread::sleep_for(300ms);
    if (!moveCartesian(
            arm, grasp_pose, "3/10 guarded grasp approach",
            cartesian_step, minimum_fraction, arm_velocity, arm_acceleration,
            &forward_approach_trajectory))
    {
        scene.applyCollisionObjects({pickup_carton});
        return fail("Final Cartesian approach failed.");
    }

    if (hold_publisher->get_subscription_count() < 1)
    {
        return fail("Gripper hold bridge subscriber is absent.");
    }
    const double pre_close_feedback_half_width =
        gripper_feedback_half_width.load();
    hold_status.store(false);
    std_msgs::msg::Float64MultiArray hold_command;
    hold_command.data = {1.0, grasp_close_target, gripper_effort};
    for (int repetition = 0; repetition < 5; ++repetition)
    {
        hold_publisher->publish(hold_command);
        std::this_thread::sleep_for(100ms);
    }
    if (!refreshBridgeStatus(node, bridge_enable_client))
    {
        return fail("Bridge rejected the gripper hold status refresh.");
    }
    const auto hold_deadline = std::chrono::steady_clock::now() + 2s;
    while (!hold_status.load() &&
           std::chrono::steady_clock::now() < hold_deadline)
    {
        std::this_thread::sleep_for(50ms);
    }
    if (!hold_status.load())
    {
        return fail("The bridge did not confirm latched gripper hold.");
    }
    hold_active = true;
    RCLCPP_WARN(
        node->get_logger(),
        "4/10 Low-force gripper close latched; waiting %.1f s before "
        "physical contact verification.",
        grasp_wait);
    std::this_thread::sleep_for(std::chrono::duration<double>(grasp_wait));

    const double first_settled_feedback_half_width =
        gripper_feedback_half_width.load();
    if (force_limited_grasp)
    {
        std::this_thread::sleep_for(
            std::chrono::duration<double>(contact_settle_sample_seconds));
    }

    const auto feedback_now_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto feedback_stamp_ns = gripper_feedback_monotonic_ns.load();
    const double feedback_age =
        static_cast<double>(feedback_now_ns - feedback_stamp_ns) * 1.0e-9;
    const double feedback_half_width = gripper_feedback_half_width.load();
    const double feedback_gap =
        gap_calibration_offset +
        gap_calibration_slope * feedback_half_width;
    const double contact_stall_gap = feedback_gap - commanded_hold_gap;
    const double force_contact_stall_half_width =
        feedback_half_width - grasp_close_target;
    const double close_travel_half_width =
        pre_close_feedback_half_width - feedback_half_width;
    const double settled_motion = std::abs(
        feedback_half_width - first_settled_feedback_half_width);
    const bool feedback_fresh =
        feedback_stamp_ns > 0 && feedback_age >= 0.0 &&
        feedback_age <= gripper_feedback_timeout;
    const bool contact_position_plausible =
        std::isfinite(feedback_gap) &&
        feedback_gap <=
            box_grasp_width + maximum_contact_gap_above_width &&
        (!force_limited_grasp ||
            feedback_gap >=
                box_grasp_width - maximum_contact_compression);
    const bool contact_stall_verified = force_limited_grasp ?
        (std::isfinite(force_contact_stall_half_width) &&
         force_contact_stall_half_width >=
            minimum_force_contact_stall_half_width) :
        (std::isfinite(contact_stall_gap) &&
         contact_stall_gap >= minimum_contact_stall_gap);
    const bool force_close_moved_and_settled =
        !force_limited_grasp ||
        (std::isfinite(pre_close_feedback_half_width) &&
         close_travel_half_width >=
            minimum_force_close_travel_half_width &&
         settled_motion <= maximum_contact_settle_motion);

    RCLCPP_WARN(
        node->get_logger(),
        "Physical grasp check: pre-close/final joint7=%.4f/%.4f m, "
        "calibrated gap=%.1f mm, close travel=%.1f mm, target stall=%.1f mm, "
        "settle motion=%.2f mm, feedback age=%.3f s.",
        pre_close_feedback_half_width,
        feedback_half_width,
        feedback_gap * 1000.0,
        close_travel_half_width * 1000.0,
        force_contact_stall_half_width * 1000.0,
        settled_motion * 1000.0,
        feedback_age);
    if (!feedback_fresh || !contact_position_plausible ||
        !contact_stall_verified || !force_close_moved_and_settled)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "NO VERIFIED CARTON CONTACT: no lift will execute. Required: fresh "
            "feedback, gap %.1f..%.1f mm, closure travel >= %.1f mm, "
            "target stall >= %.1f mm, and settle motion <= %.1f mm.",
            (box_grasp_width - maximum_contact_compression) * 1000.0,
            (box_grasp_width + maximum_contact_gap_above_width) * 1000.0,
            minimum_force_close_travel_half_width * 1000.0,
            minimum_force_contact_stall_half_width * 1000.0,
            maximum_contact_settle_motion * 1000.0);
        if (!releaseAndRetreatWithoutLift())
        {
            return fail(
                "Unverified grasp and automatic release/retreat did not complete.");
        }
        if (return_to_safe_park &&
            !moveNamedTarget(arm, safe_park_target))
        {
            return fail(
                "Unverified grasp was released, but safe park failed.");
        }
        RCLCPP_ERROR(
            node->get_logger(),
            "Grasp rejected safely: carton was not attached in MoveIt and was not lifted.");
        (void)gripper_feedback_subscription;
        (void)status_subscription;
        return finish(3);
    }

    RCLCPP_WARN(
        node->get_logger(),
        "VERIFIED LOW-FORCE CARTON CONTACT: the gripper moved inward and "
        "settled against the measured carton width before the close target.");

    if (stage == "grasp_test")
    {
        if (!releaseAndRetreatWithoutLift())
        {
            return fail("Grasp test contact passed, but release/retreat failed.");
        }
        if (return_to_safe_park &&
            !moveNamedTarget(arm, safe_park_target))
        {
            return fail("Grasp test passed, but final safe park failed.");
        }
        RCLCPP_INFO(
            node->get_logger(),
            "SUCCESS: grasp_test verified contact, released at table height, "
            "retreated, and performed no lift.");
        (void)gripper_feedback_subscription;
        (void)status_subscription;
        return finish(0);
    }

    if (!attachCarton(scene, box_x, box_y, carton_center_z, box_size))
    {
        return fail("MoveIt virtual carton attachment failed.");
    }
    std::this_thread::sleep_for(300ms);

    if (!moveCartesian(
            arm, pick_high_pose, "5/10 vertical lift",
            cartesian_step, minimum_fraction, arm_velocity, arm_acceleration,
            &forward_lift_trajectory))
    {
        return fail("Lift failed while the gripper remains latched.");
    }

    if (stage == "pick_test")
    {
        const auto reverse_lift = reverseTrajectory(forward_lift_trajectory);
        if (!executeStoredTrajectory(
                arm, reverse_lift, "6/10 pick-test exact inverse lower"))
        {
            return fail("Pick-test inverse lower failed.");
        }
        arm.detachObject(kCartonId);
        scene.removeCollisionObjects({kCartonId});
        std::this_thread::sleep_for(300ms);
        if (!callTrigger(node, release_hold_client, "release gripper hold"))
        {
            return fail("Could not clear the gripper hold.");
        }
        hold_active = false;
        if (!setGripperPosition(gripper, gripper_open, 0.02, 0.002))
        {
            return fail("Could not open the gripper after lowering.");
        }
        scene.applyCollisionObjects({pickup_carton});
        const auto reverse_approach =
            reverseTrajectory(forward_approach_trajectory);
        if (!executeStoredTrajectory(
                arm, reverse_approach, "7/10 pick-test exact inverse retreat"))
        {
            return fail("Pick-test reverse retreat failed.");
        }
    }
    else
    {
        if (!planAndExecuteTransfer(
                arm,
                place_high_pose,
                forward_transfer_trajectory))
        {
            return fail(
                "High transfer/reorientation failed while the gripper remains latched.");
        }
        RCLCPP_INFO(
            node->get_logger(),
            "6/10 Stored %zu forward transfer points for exact reversal.",
            forward_transfer_trajectory.joint_trajectory.points.size());
        if (!moveCartesian(
                arm, release_pose, "7/10 controlled release descent",
                cartesian_step, minimum_fraction, arm_velocity, arm_acceleration,
                &forward_release_descent_trajectory))
        {
            return fail("Release descent failed while the gripper remains latched.");
        }
        std::this_thread::sleep_for(std::chrono::duration<double>(release_settle));

        arm.detachObject(kCartonId);
        scene.removeCollisionObjects({kCartonId});
        std::this_thread::sleep_for(300ms);
        if (!callTrigger(node, release_hold_client, "release gripper hold"))
        {
            return fail("Could not clear the gripper hold at the release point.");
        }
        hold_active = false;
        if (!setGripperPosition(gripper, gripper_open, 0.02, 0.002))
        {
            return fail("Could not open the gripper at the release point.");
        }

        const auto placed_carton = makeBox(
            kCartonId,
            place_x,
            place_y,
            place_surface_z + release_clearance + box_size.z / 2.0,
            box_size);
        RCLCPP_WARN(
            node->get_logger(),
            "8/10 Carton released without throwing; beginning exact waypoint reversal.");

        const auto reverse_release_descent =
            reverseTrajectory(forward_release_descent_trajectory);
        const auto reverse_transfer =
            reverseTrajectory(forward_transfer_trajectory);
        if (!executeStoredTrajectory(
                arm,
                reverse_release_descent,
                "inverse 1/4 exact stored release -> place_high"))
        {
            return fail("The post-release vertical retreat failed.");
        }
        // The open fingers can still overlap the carton body at the release pose.
        // Add the placed carton only after reaching the high clearance pose,
        // otherwise the reverse path starts in collision and is rejected.
        if (!scene.applyCollisionObjects({placed_carton}))
        {
            return fail("Could not add the placed carton collision object.");
        }
        std::this_thread::sleep_for(300ms);
        const auto reverse_lift = reverseTrajectory(forward_lift_trajectory);
        const auto reverse_approach =
            reverseTrajectory(forward_approach_trajectory);
        if (!executeStoredTrajectory(
                arm,
                reverse_transfer,
                "inverse 2/4 exact stored place_high -> pick_high") ||
            !executeStoredTrajectory(
                arm,
                reverse_lift,
                "inverse 3/4 exact stored pick_high -> original grasp") ||
            !executeStoredTrajectory(
                arm,
                reverse_approach,
                "inverse 4/4 exact stored grasp -> pregrasp"))
        {
            return fail("A reverse-path segment failed after safe release.");
        }
    }

    if (return_to_safe_park)
    {
        RCLCPP_WARN(
            node->get_logger(),
            "9/10 Moving from the reversed pregrasp waypoint to '%s'.",
            safe_park_target.c_str());
        if (!moveNamedTarget(arm, safe_park_target))
        {
            return fail("Reverse path completed, but final safe park failed.");
        }
    }

    RCLCPP_INFO(
        node->get_logger(),
        "10/10 SUCCESS: carton task and inverse waypoint return completed.");
    (void)gripper_feedback_subscription;
    (void)status_subscription;
    return finish(0);
}
