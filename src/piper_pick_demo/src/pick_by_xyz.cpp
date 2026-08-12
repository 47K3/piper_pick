#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_trajectory/robot_trajectory.h>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

using MoveGroupInterface =
    moveit::planning_interface::MoveGroupInterface;
using FollowJointTrajectory =
    control_msgs::action::FollowJointTrajectory;
using FollowJointTrajectoryClient =
    rclcpp_action::Client<FollowJointTrajectory>;

struct BoxObstacle
{
    std::string id;
    double x;
    double y;
    double z;
    double size_x;
    double size_y;
    double size_z;
};

struct CylinderObstacle
{
    std::string id;
    double x;
    double y;
    double z;
    double radius;
    double height;
};

struct PerceptionBagTarget
{
    double x;
    double y;
    double z;
    double yaw;
    geometry_msgs::msg::Quaternion orientation;
    std::optional<double> insertion_depth;
    int observation_waypoint;
};

struct CarryTrajectoryMetrics
{
    double joint6_start{0.0};
    double joint6_end{0.0};
    double maximum_joint6_delta{0.0};
    double maximum_joint6_velocity{0.0};
    double maximum_joint6_acceleration{0.0};
    double total_joint_motion{0.0};
    double endpoint_tcp_y{0.0};
    double joint6_target_error{0.0};
    double minimum_vertical_alignment{1.0};
    double maximum_vertical_tilt{0.0};
};

class PlatformPoseInbox
{
public:
    void store(const geometry_msgs::msg::PoseStamped& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = message;
    }

    void clear()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_.reset();
    }

    std::optional<geometry_msgs::msg::PoseStamped> takeFresh(
        const rclcpp::Time& now,
        const std::string& expected_frame,
        double maximum_age)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!latest_)
        {
            return std::nullopt;
        }
        auto message = *latest_;
        latest_.reset();
        std::string frame = message.header.frame_id;
        if (!frame.empty() && frame.front() == '/')
        {
            frame.erase(frame.begin());
        }
        std::string normalized_expected = expected_frame;
        if (!normalized_expected.empty() &&
            normalized_expected.front() == '/')
        {
            normalized_expected.erase(normalized_expected.begin());
        }
        if (frame != normalized_expected)
        {
            return std::nullopt;
        }
        const auto& pose = message.pose;
        const std::vector<double> values{
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        };
        if (!std::all_of(
                values.begin(), values.end(),
                [](double value) { return std::isfinite(value); }))
        {
            return std::nullopt;
        }
        const rclcpp::Time stamp(message.header.stamp);
        if (stamp.nanoseconds() == 0)
        {
            return std::nullopt;
        }
        const double age = (now - stamp).seconds();
        if (age < -0.10 || age > maximum_age)
        {
            return std::nullopt;
        }
        return message;
    }

private:
    std::mutex mutex_;
    std::optional<geometry_msgs::msg::PoseStamped> latest_;
};

enum class SupervisedDecision
{
    Continue,
    FinishInsertion,
    Abort
};

class SupervisedMotionGate
{
public:
    SupervisedMotionGate(
        const rclcpp::Node::SharedPtr& node,
        bool enabled,
        double timeout_seconds)
        : node_(node),
          enabled_(enabled),
          timeout_seconds_(timeout_seconds)
    {
        if (!enabled_)
        {
            return;
        }

        const auto latched = rclcpp::QoS(1).reliable().transient_local();
        status_publisher_ = node_->create_publisher<std_msgs::msg::String>(
            "~/supervision_status", latched);
        continue_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "~/confirm_next_step",
            [this](
                const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response)
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!waiting_)
                {
                    response->success = false;
                    response->message =
                        "No supervised motion step is currently awaiting "
                        "confirmation.";
                    return;
                }
                if (approved_)
                {
                    response->success = false;
                    response->message =
                        "The current step is already confirmed; wait for "
                        "the next WAITING status.";
                    return;
                }
                approved_ = true;
                response->success = true;
                response->message = "Confirmed supervised step: " + stage_;
            });
        abort_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "~/abort_supervised_motion",
            [this](
                const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                std::shared_ptr<std_srvs::srv::Trigger::Response> response)
            {
                abort_requested_.store(true);
                response->success = true;
                response->message =
                    "Supervised motion abort requested; the task will "
                    "retract before returning to safe_park.";
            });
        finish_insertion_service_ =
            node_->create_service<std_srvs::srv::Trigger>(
                "~/finish_insertion",
                [this](
                    const std::shared_ptr<
                        std_srvs::srv::Trigger::Request>,
                    std::shared_ptr<
                        std_srvs::srv::Trigger::Response> response)
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (!waiting_ || !finish_insertion_allowed_)
                    {
                        response->success = false;
                        response->message =
                            "Early finish is available only while an "
                            "insertion segment is awaiting confirmation.";
                        return;
                    }
                    if (approved_ || finish_insertion_requested_)
                    {
                        response->success = false;
                        response->message =
                            "The current supervised decision is already "
                            "recorded; wait for the next status.";
                        return;
                    }
                    finish_insertion_requested_ = true;
                    response->success = true;
                    response->message =
                        "Keeping the current TCP pose and ending insertion "
                        "early after: " + stage_ + ". A separate gripper "
                        "close confirmation is still required.";
                });
        publish("IDLE", "waiting_for_supervised_stage");
    }

    SupervisedDecision waitForDecision(
        const std::string& stage,
        bool allow_finish_insertion = false)
    {
        if (!enabled_)
        {
            return SupervisedDecision::Continue;
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            stage_ = stage;
            approved_ = false;
            finish_insertion_requested_ = false;
            finish_insertion_allowed_ = allow_finish_insertion;
            waiting_ = true;
        }
        publish("WAITING", stage);
        RCLCPP_WARN(
            node_->get_logger(),
            "SUPERVISED MOTION PAUSED: inspect the physical finger/handle "
            "clearance for '%s', then call %s/confirm_next_step. During "
            "an insertion gate, %s/finish_insertion keeps the current TCP "
            "pose and advances to the separate close gate. Call "
            "%s/abort_supervised_motion to retract and stop.",
            stage.c_str(),
            node_->get_fully_qualified_name(),
            node_->get_fully_qualified_name(),
            node_->get_fully_qualified_name());

        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::duration<double>(timeout_seconds_);
        while (rclcpp::ok() &&
               std::chrono::steady_clock::now() < deadline)
        {
            if (abort_requested_.load())
            {
                clearWaiting();
                publish("ABORTED", stage);
                return SupervisedDecision::Abort;
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (finish_insertion_requested_)
                {
                    waiting_ = false;
                    finish_insertion_requested_ = false;
                    finish_insertion_allowed_ = false;
                    publish("FINISH_INSERTION", stage);
                    return SupervisedDecision::FinishInsertion;
                }
                if (approved_)
                {
                    waiting_ = false;
                    finish_insertion_allowed_ = false;
                    publish("CONFIRMED", stage);
                    return SupervisedDecision::Continue;
                }
            }
            std::this_thread::sleep_for(100ms);
        }

        clearWaiting();
        publish("TIMED_OUT", stage);
        RCLCPP_ERROR(
            node_->get_logger(),
            "Supervised confirmation timed out for '%s'.",
            stage.c_str());
        return SupervisedDecision::Abort;
    }

private:
    void clearWaiting()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        waiting_ = false;
        approved_ = false;
        finish_insertion_requested_ = false;
        finish_insertion_allowed_ = false;
    }

    void publish(
        const std::string& state,
        const std::string& stage)
    {
        if (!status_publisher_)
        {
            return;
        }
        std_msgs::msg::String message;
        message.data =
            "{\"interface_version\":\"piper_supervised_motion/v1\","
            "\"state\":\"" + state + "\",\"stage\":\"" + stage +
            "\"}";
        status_publisher_->publish(message);
    }

    rclcpp::Node::SharedPtr node_;
    bool enabled_;
    double timeout_seconds_;
    std::mutex mutex_;
    bool waiting_{false};
    bool approved_{false};
    bool finish_insertion_requested_{false};
    bool finish_insertion_allowed_{false};
    std::atomic<bool> abort_requested_{false};
    std::string stage_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr continue_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr abort_service_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr
        finish_insertion_service_;
};

static const std::map<
    std::string,
    std::pair<double, double>>& physicalPiperJointLimits()
{
    static const std::map<std::string, std::pair<double, double>> limits{
        {"joint1", {-2.6179, 2.6179}},
        {"joint2", {0.0, 3.14}},
        {"joint3", {-2.967, 0.0}},
        {"joint4", {-1.745, 1.745}},
        {"joint5", {-1.22, 1.22}},
        {"joint6", {-2.09439, 2.09439}}
    };
    return limits;
}

static moveit_msgs::msg::Constraints makePhysicalPiperJointConstraints(
    double boundary_inset)
{
    const auto& limits = physicalPiperJointLimits();

    moveit_msgs::msg::Constraints constraints;
    constraints.name = "physical_piper_joint_limits";
    for (const auto& [joint_name, bounds] : limits)
    {
        const double lower = bounds.first + boundary_inset;
        const double upper = bounds.second - boundary_inset;
        moveit_msgs::msg::JointConstraint constraint;
        constraint.joint_name = joint_name;
        constraint.position = 0.5 * (lower + upper);
        constraint.tolerance_below = constraint.position - lower;
        constraint.tolerance_above = upper - constraint.position;
        constraint.weight = 1.0;
        constraints.joint_constraints.push_back(constraint);
    }
    return constraints;
}

static std::optional<PerceptionBagTarget> waitForPerceptionBagTarget(
    const rclcpp::Node::SharedPtr& node,
    const std::string& topic,
    const std::string& expected_frame,
    double timeout_seconds,
    double max_age_seconds,
    bool require_adaptive_insertion_depth,
    const std::string& insertion_depth_topic)
{
    std::optional<geometry_msgs::msg::PoseStamped> latest;
    std::optional<std_msgs::msg::Float64MultiArray>
        latest_insertion_selection;
    const auto quality_of_service =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    const auto subscription =
        node->create_subscription<geometry_msgs::msg::PoseStamped>(
            topic,
            quality_of_service,
            [&latest](const geometry_msgs::msg::PoseStamped& message)
            {
                latest = message;
            });
    (void)subscription;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
        insertion_depth_subscription;
    if (require_adaptive_insertion_depth)
    {
        insertion_depth_subscription = node->create_subscription<
            std_msgs::msg::Float64MultiArray>(
                insertion_depth_topic,
                quality_of_service,
                [&latest_insertion_selection](
                    const std_msgs::msg::Float64MultiArray& message)
                {
                    latest_insertion_selection = message;
                });
    }
    (void)insertion_depth_subscription;

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(timeout_seconds);
    std::string last_rejection = "No pose received.";

    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
        executor.spin_some();
        if (!latest)
        {
            std::this_thread::sleep_for(10ms);
            continue;
        }
        if (require_adaptive_insertion_depth &&
            !latest_insertion_selection)
        {
            last_rejection =
                "Pose received; waiting for its observation-waypoint "
                "insertion-depth selection.";
            std::this_thread::sleep_for(10ms);
            continue;
        }

        const auto message = *latest;
        latest.reset();
        std::string frame = message.header.frame_id;
        if (!frame.empty() && frame.front() == '/')
        {
            frame.erase(frame.begin());
        }
        std::string normalized_expected = expected_frame;
        if (!normalized_expected.empty() &&
            normalized_expected.front() == '/')
        {
            normalized_expected.erase(normalized_expected.begin());
        }
        if (frame != normalized_expected)
        {
            last_rejection =
                "Expected frame '" + normalized_expected +
                "', received '" + frame + "'.";
            continue;
        }

        const auto& pose = message.pose;
        const std::vector<double> values{
            pose.position.x,
            pose.position.y,
            pose.position.z,
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w
        };
        if (!std::all_of(
                values.begin(), values.end(),
                [](double value) { return std::isfinite(value); }))
        {
            last_rejection = "Pose contains a non-finite value.";
            continue;
        }

        const rclcpp::Time stamp(message.header.stamp);
        if (stamp.nanoseconds() == 0)
        {
            last_rejection = "Pose timestamp is zero.";
            continue;
        }
        const double age = (node->now() - stamp).seconds();
        if (age < -0.10 || age > max_age_seconds)
        {
            last_rejection =
                "Pose age " + std::to_string(age) +
                " seconds is outside the accepted range.";
            continue;
        }

        tf2::Quaternion quaternion;
        tf2::fromMsg(pose.orientation, quaternion);
        if (quaternion.length2() < 1.0e-12)
        {
            last_rejection = "Pose quaternion has zero norm.";
            continue;
        }
        quaternion.normalize();
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

        std::optional<double> insertion_depth;
        int observation_waypoint = -1;
        if (require_adaptive_insertion_depth)
        {
            const auto& selection = latest_insertion_selection->data;
            if (selection.size() != 2 ||
                !std::isfinite(selection[0]) ||
                !std::isfinite(selection[1]))
            {
                last_rejection =
                    "Adaptive insertion selection must contain two finite "
                    "values: waypoint index and depth.";
                latest_insertion_selection.reset();
                continue;
            }
            const double rounded_waypoint = std::round(selection[0]);
            if (std::abs(selection[0] - rounded_waypoint) > 1.0e-9 ||
                rounded_waypoint < 0.0 || rounded_waypoint > 17.0 ||
                selection[1] < 0.005 || selection[1] > 0.05)
            {
                last_rejection =
                    "Adaptive insertion waypoint/depth is outside the "
                    "accepted range.";
                latest_insertion_selection.reset();
                continue;
            }
            observation_waypoint = static_cast<int>(rounded_waypoint);
            insertion_depth = selection[1];
        }

        executor.remove_node(node);
        RCLCPP_INFO(
            node->get_logger(),
            "Accepted perception target from %s: "
            "base_link=(%.4f, %.4f, %.4f, yaw=%.4f), age=%.3f s.",
            topic.c_str(),
            pose.position.x,
            pose.position.y,
            pose.position.z,
            yaw,
            age);
        return PerceptionBagTarget{
            pose.position.x,
            pose.position.y,
            pose.position.z,
            yaw,
            pose.orientation,
            insertion_depth,
            observation_waypoint
        };
    }

    executor.remove_node(node);
    RCLCPP_ERROR(
        node->get_logger(),
        "No valid perception bag target arrived on %s within %.2f s: %s",
        topic.c_str(),
        timeout_seconds,
        last_rejection.c_str());
    return std::nullopt;
}

static moveit_msgs::msg::CollisionObject makeBoxObstacle(
    const std::string& frame_id,
    const BoxObstacle& obstacle)
{
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = frame_id;
    object.id = obstacle.id;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {
        obstacle.size_x,
        obstacle.size_y,
        obstacle.size_z
    };

    geometry_msgs::msg::Pose pose;
    pose.position.x = obstacle.x;
    pose.position.y = obstacle.y;
    pose.position.z = obstacle.z;
    pose.orientation.w = 1.0;

    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(pose);
    object.operation =
        moveit_msgs::msg::CollisionObject::ADD;
    return object;
}

static moveit_msgs::msg::CollisionObject makeCylinderObstacle(
    const std::string& frame_id,
    const CylinderObstacle& obstacle)
{
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = frame_id;
    object.id = obstacle.id;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    primitive.dimensions = {
        obstacle.height,
        obstacle.radius
    };

    geometry_msgs::msg::Pose pose;
    pose.position.x = obstacle.x;
    pose.position.y = obstacle.y;
    pose.position.z = obstacle.z;
    pose.orientation.w = 1.0;

    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(pose);
    object.operation =
        moveit_msgs::msg::CollisionObject::ADD;
    return object;
}

static moveit_msgs::msg::CollisionObject makePlatformFromTopPose(
    const geometry_msgs::msg::PoseStamped& top_pose,
    double size_x,
    double size_y,
    double size_z)
{
    moveit_msgs::msg::CollisionObject object;
    object.header = top_pose.header;
    object.id = "perceived_drop_platform";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {size_x, size_y, size_z};

    geometry_msgs::msg::Pose centre = top_pose.pose;
    tf2::Quaternion orientation;
    tf2::fromMsg(top_pose.pose.orientation, orientation);
    orientation.normalize();
    const tf2::Vector3 normal = tf2::quatRotate(
        orientation, tf2::Vector3(0.0, 0.0, 1.0));
    centre.position.x -= normal.x() * size_z / 2.0;
    centre.position.y -= normal.y() * size_z / 2.0;
    centre.position.z -= normal.z() * size_z / 2.0;

    object.primitives.push_back(primitive);
    object.primitive_poses.push_back(centre);
    object.operation = moveit_msgs::msg::CollisionObject::ADD;
    return object;
}

static bool applyMountedSceneCollisionGeometry(
    moveit::planning_interface::PlanningSceneInterface& scene,
    const BoxObstacle& go2_body,
    const CylinderObstacle& mount,
    const BoxObstacle& platform,
    const BoxObstacle& drop_platform,
    bool include_drop_platform)
{
    constexpr const char* frame_id = "base_link";

    std::vector<moveit_msgs::msg::CollisionObject> objects{
        makeBoxObstacle(frame_id, go2_body),
        makeCylinderObstacle(frame_id, mount),
        makeBoxObstacle(frame_id, platform)
    };

    if (include_drop_platform)
    {
        objects.push_back(
            makeBoxObstacle(frame_id, drop_platform));
    }

    return scene.applyCollisionObjects(objects);
}

static bool planAndExecuteNamedTarget(
    MoveGroupInterface& group,
    const std::string& target_name,
    const std::map<std::string, double>& joint_offsets = {})
{
    group.stop();
    group.clearPoseTargets();
    group.setStartStateToCurrentState();

    if (!group.setNamedTarget(target_name))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Named target '%s' does not exist in group '%s'.",
            target_name.c_str(),
            group.getName().c_str());
        return false;
    }

    const auto current_values =
        group.getCurrentJointValues();
    const auto joint_names =
        group.getJointNames();
    auto target_values =
        group.getNamedTargetValues(target_name);

    for (const auto& [joint_name, offset] : joint_offsets)
    {
        const auto target = target_values.find(joint_name);
        if (target == target_values.end())
        {
            RCLCPP_ERROR(
                rclcpp::get_logger("pick_takeaway_bag"),
                "Named target '%s' has no joint '%s' for offset %.4f rad.",
                target_name.c_str(),
                joint_name.c_str(),
                offset);
            return false;
        }
        target->second += offset;
        RCLCPP_INFO(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Named target '%s': %s offset=%+.4f rad, target=%.6f rad.",
            target_name.c_str(),
            joint_name.c_str(),
            offset,
            target->second);
    }

    if (!joint_offsets.empty() &&
        !group.setJointValueTarget(target_values))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Adjusted named target '%s' violates the arm joint bounds.",
            target_name.c_str());
        return false;
    }

    bool already_at_target =
        current_values.size() == joint_names.size();
    for (std::size_t index = 0;
         already_at_target && index < joint_names.size();
         ++index)
    {
        const auto target =
            target_values.find(joint_names[index]);
        already_at_target =
            target != target_values.end() &&
            std::abs(current_values[index] - target->second) < 1.0e-3;
    }

    if (already_at_target)
    {
        RCLCPP_INFO(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Arm is already at named target '%s'.",
            target_name.c_str());
        return true;
    }

    MoveGroupInterface::Plan plan;

    if (group.plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Failed to plan to named target '%s'.",
            target_name.c_str());
        return false;
    }

    const bool executed =
        group.execute(plan) ==
        moveit::core::MoveItErrorCode::SUCCESS;

    group.stop();
    return executed;
}

static bool trajectoryJoint6WithinLimit(
    const moveit_msgs::msg::RobotTrajectory& trajectory,
    double maximum_joint6_delta)
{
    if (maximum_joint6_delta <= 0.0)
    {
        return true;
    }

    const auto& joint_trajectory = trajectory.joint_trajectory;
    const auto joint6_name = std::find(
        joint_trajectory.joint_names.begin(),
        joint_trajectory.joint_names.end(),
        "joint6");

    if (joint6_name == joint_trajectory.joint_names.end() ||
        joint_trajectory.points.empty())
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Cannot verify wrist motion in the planned trajectory.");
        return false;
    }

    const std::size_t joint6_index =
        static_cast<std::size_t>(std::distance(
            joint_trajectory.joint_names.begin(),
            joint6_name));
    const auto& first_positions =
        joint_trajectory.points.front().positions;

    if (joint6_index >= first_positions.size())
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Planned trajectory has no joint6 position data.");
        return false;
    }

    const double start_joint6 =
        first_positions[joint6_index];
    double end_joint6 = start_joint6;
    double largest_joint6_delta = 0.0;

    for (const auto& point : joint_trajectory.points)
    {
        if (joint6_index >= point.positions.size())
        {
            RCLCPP_ERROR(
                rclcpp::get_logger("pick_takeaway_bag"),
                "Planned trajectory has incomplete joint6 data.");
            return false;
        }

        end_joint6 = point.positions[joint6_index];
        largest_joint6_delta = std::max(
            largest_joint6_delta,
            std::abs(end_joint6 - start_joint6));
    }

    RCLCPP_INFO(
        rclcpp::get_logger("pick_takeaway_bag"),
        "Carry wrist check: joint6 start=%.3f, end=%.3f, "
        "maximum delta=%.3f rad (limit=%.3f rad)",
        start_joint6,
        end_joint6,
        largest_joint6_delta,
        maximum_joint6_delta);

    if (largest_joint6_delta > maximum_joint6_delta)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Refusing to execute carry trajectory because joint6 "
            "would rotate %.3f rad and destabilize the grasp.",
            largest_joint6_delta);
        return false;
    }

    return true;
}

static bool planJointTarget(
    MoveGroupInterface& group,
    const std::map<std::string, double>& target_values,
    MoveGroupInterface::Plan& plan,
    double maximum_joint6_delta = -1.0)
{
    group.stop();
    group.clearPoseTargets();
    group.setStartStateToCurrentState();

    if (!group.setJointValueTarget(target_values))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Preset joint target violates the arm joint bounds.");
        return false;
    }

    if (group.plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Failed to plan to the preset arm joint target.");
        return false;
    }

    return trajectoryJoint6WithinLimit(
        plan.trajectory_,
        maximum_joint6_delta);
}

static bool planAndExecuteJointTarget(
    MoveGroupInterface& group,
    const std::map<std::string, double>& target_values,
    double maximum_joint6_delta = -1.0)
{
    MoveGroupInterface::Plan plan;
    if (!planJointTarget(
            group,
            target_values,
            plan,
            maximum_joint6_delta))
    {
        return false;
    }

    const bool executed =
        group.execute(plan) ==
        moveit::core::MoveItErrorCode::SUCCESS;

    group.stop();
    return executed;
}

static bool planAndExecutePose(
    MoveGroupInterface& group,
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<
        moveit_msgs::srv::GetPositionIK>::SharedPtr& ik_client,
    const geometry_msgs::msg::Pose& target,
    const std::string& target_link)
{
    if (!ik_client->wait_for_service(5s))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "MoveIt /compute_ik service is unavailable.");
        return false;
    }

    auto request =
        std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    request->ik_request.group_name = group.getName();
    request->ik_request.ik_link_name = target_link;
    request->ik_request.avoid_collisions = true;
    request->ik_request.robot_state.is_diff = true;
    request->ik_request.timeout.sec = 1;
    request->ik_request.pose_stamped.header.frame_id =
        group.getPoseReferenceFrame();
    request->ik_request.pose_stamped.header.stamp = node->now();
    request->ik_request.pose_stamped.pose = target;

    auto future = ik_client->async_send_request(request);
    if (future.wait_for(2s) != std::future_status::ready)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Collision-aware IK request timed out.");
        return false;
    }

    const auto response = future.get();
    if (!response || response->error_code.val !=
        moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Collision-aware IK failed for the visual approach (code=%d).",
            response ? response->error_code.val : 0);
        return false;
    }

    const auto& solution = response->solution.joint_state;
    const std::map<std::string, double> all_joint_values = [&solution]()
    {
        std::map<std::string, double> values;
        for (std::size_t index = 0;
             index < solution.name.size() &&
             index < solution.position.size();
             ++index)
        {
            values[solution.name[index]] = solution.position[index];
        }
        return values;
    }();

    std::map<std::string, double> arm_joint_target;
    for (int index = 1; index <= 6; ++index)
    {
        const std::string joint_name =
            "joint" + std::to_string(index);
        const auto value = all_joint_values.find(joint_name);
        if (value == all_joint_values.end())
        {
            RCLCPP_ERROR(
                rclcpp::get_logger("pick_takeaway_bag"),
                "Collision-aware IK response omitted %s.",
                joint_name.c_str());
            return false;
        }
        arm_joint_target[joint_name] = value->second;
    }

    constexpr double maximum_joint6_limit_adjustment = 0.06;
    constexpr double physical_limit_inset = 0.0005;
    const auto& physical_limits = physicalPiperJointLimits();
    for (auto& [joint_name, value] : arm_joint_target)
    {
        const auto limits = physical_limits.find(joint_name);
        if (limits == physical_limits.end())
        {
            return false;
        }
        const double lower = limits->second.first + physical_limit_inset;
        const double upper = limits->second.second - physical_limit_inset;
        if (value >= lower && value <= upper)
        {
            continue;
        }
        const double adjusted = std::clamp(value, lower, upper);
        const double adjustment = std::abs(adjusted - value);
        if (joint_name != "joint6" ||
            adjustment > maximum_joint6_limit_adjustment)
        {
            RCLCPP_ERROR(
                rclcpp::get_logger("pick_takeaway_bag"),
                "Collision-aware IK returned %s=%.3f rad outside the "
                "physical [%.3f, %.3f] rad envelope; refusing to alter "
                "a non-wrist or large-limit solution.",
                joint_name.c_str(),
                value,
                lower,
                upper);
            return false;
        }
        RCLCPP_WARN(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Collision-aware IK returned joint6=%.3f rad, %.3f rad "
            "outside the inset physical wrist limit. Clamping only "
            "joint6 to %.3f rad; TCP position is unchanged and wrist "
            "roll changes by at most %.3f rad.",
            value,
            adjustment,
            adjusted,
            maximum_joint6_limit_adjustment);
        value = adjusted;
    }

    RCLCPP_INFO(
        rclcpp::get_logger("pick_takeaway_bag"),
        "Collision-aware IK selected approach joints: "
        "[%.3f, %.3f, %.3f, %.3f, %.3f, %.3f] rad.",
        arm_joint_target["joint1"],
        arm_joint_target["joint2"],
        arm_joint_target["joint3"],
        arm_joint_target["joint4"],
        arm_joint_target["joint5"],
        arm_joint_target["joint6"]);

    return planAndExecuteJointTarget(group, arm_joint_target);
}

static std::optional<std::map<std::string, double>>
requestCollisionAwareIKTarget(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<
        moveit_msgs::srv::GetPositionIK>::SharedPtr& ik_client,
    const std::string& group_name,
    const geometry_msgs::msg::Pose& target,
    const std::string& target_link,
    const std::map<std::string, double>& seed,
    double timeout_seconds)
{
    auto request =
        std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
    request->ik_request.group_name = group_name;
    request->ik_request.ik_link_name = target_link;
    request->ik_request.avoid_collisions = true;
    request->ik_request.robot_state.is_diff = true;
    for (const auto& [joint_name, value] : seed)
    {
        request->ik_request.robot_state.joint_state.name.push_back(
            joint_name);
        request->ik_request.robot_state.joint_state.position.push_back(
            value);
    }
    const auto timeout_nanoseconds = static_cast<std::int64_t>(
        std::llround(timeout_seconds * 1.0e9));
    request->ik_request.timeout.sec = static_cast<std::int32_t>(
        timeout_nanoseconds / 1000000000LL);
    request->ik_request.timeout.nanosec = static_cast<std::uint32_t>(
        timeout_nanoseconds % 1000000000LL);
    request->ik_request.pose_stamped.header.frame_id = "base_link";
    request->ik_request.pose_stamped.header.stamp = node->now();
    request->ik_request.pose_stamped.pose = target;

    auto future = ik_client->async_send_request(request);
    if (future.wait_for(std::chrono::duration<double>(
            timeout_seconds + 0.5)) != std::future_status::ready)
    {
        return std::nullopt;
    }

    const auto response = future.get();
    if (!response || response->error_code.val !=
        moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        return std::nullopt;
    }

    std::map<std::string, double> all_joint_values;
    const auto& solution = response->solution.joint_state;
    for (std::size_t index = 0;
         index < solution.name.size() &&
         index < solution.position.size();
         ++index)
    {
        all_joint_values[solution.name[index]] =
            solution.position[index];
    }

    std::map<std::string, double> arm_joint_target;
    for (int index = 1; index <= 6; ++index)
    {
        const std::string joint_name =
            "joint" + std::to_string(index);
        const auto value = all_joint_values.find(joint_name);
        if (value == all_joint_values.end())
        {
            return std::nullopt;
        }
        arm_joint_target[joint_name] = value->second;
    }
    return arm_joint_target;
}

static bool planCartesian(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& target,
    moveit_msgs::msg::RobotTrajectory& trajectory,
    double minimum_fraction = 0.95,
    double velocity_scaling_factor = 1.0,
    double acceleration_scaling_factor = 1.0)
{
    group.stop();
    group.clearPoseTargets();
    group.setStartStateToCurrentState();

    std::vector<geometry_msgs::msg::Pose> waypoints{target};

    moveit_msgs::msg::MoveItErrorCodes error_code;

    const double fraction = group.computeCartesianPath(
        waypoints,
        0.005,
        0.0,
        trajectory,
        true,
        &error_code);

    RCLCPP_INFO(
        rclcpp::get_logger("pick_takeaway_bag"),
        "Cartesian path achieved %.1f%%, error code=%d",
        fraction * 100.0,
        error_code.val);

    if (fraction < minimum_fraction)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Cartesian path incomplete; trajectory will not be executed.");
        return false;
    }

    const double time_stretch = std::max(
        1.0 / velocity_scaling_factor,
        1.0 / std::sqrt(acceleration_scaling_factor));
    if (time_stretch > 1.0)
    {
        const double effective_velocity_scale = 1.0 / time_stretch;
        const double effective_acceleration_scale =
            effective_velocity_scale * effective_velocity_scale;

        for (auto& point : trajectory.joint_trajectory.points)
        {
            const double original_seconds =
                static_cast<double>(point.time_from_start.sec) +
                static_cast<double>(point.time_from_start.nanosec) * 1.0e-9;
            const auto scaled_nanoseconds =
                static_cast<std::int64_t>(std::llround(
                    original_seconds * time_stretch * 1.0e9));
            point.time_from_start.sec = static_cast<std::int32_t>(
                scaled_nanoseconds / 1000000000LL);
            point.time_from_start.nanosec = static_cast<std::uint32_t>(
                scaled_nanoseconds % 1000000000LL);

            for (double& velocity : point.velocities)
            {
                velocity *= effective_velocity_scale;
            }
            for (double& acceleration : point.accelerations)
            {
                acceleration *= effective_acceleration_scale;
            }
        }

        RCLCPP_INFO(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Cartesian trajectory slowed: velocity scale=%.3f, "
            "acceleration scale=%.3f, time stretch=%.1fx",
            effective_velocity_scale,
            effective_acceleration_scale,
            time_stretch);
    }

    return true;
}

static bool trajectoryPreservesVerticalGripper(
    MoveGroupInterface& group,
    const moveit_msgs::msg::RobotTrajectory& trajectory,
    const geometry_msgs::msg::Quaternion& expected_orientation,
    double maximum_orientation_deviation,
    double maximum_vertical_tilt,
    bool allow_vertical_axis_rotation = false)
{
    const auto reference_state = group.getCurrentState(2.0);
    if (!reference_state)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Cannot verify the vertical carry trajectory without a "
            "current MoveIt robot state.");
        return false;
    }

    Eigen::Quaterniond expected(
        expected_orientation.w,
        expected_orientation.x,
        expected_orientation.y,
        expected_orientation.z);
    if (expected.squaredNorm() < 1.0e-12)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Vertical carry expected orientation has zero norm.");
        return false;
    }
    expected.normalize();

    robot_trajectory::RobotTrajectory decoded(
        group.getRobotModel(),
        group.getName());
    decoded.setRobotTrajectoryMsg(
        *reference_state,
        trajectory);
    if (decoded.empty())
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Vertical carry trajectory contains no robot states.");
        return false;
    }

    double largest_orientation_deviation = 0.0;
    double smallest_opening_axis_vertical_alignment = 1.0;
    for (std::size_t index = 0;
         index < decoded.getWayPointCount();
         ++index)
    {
        const Eigen::Isometry3d& transform =
            decoded.getWayPoint(index).getGlobalLinkTransform(
                "tcp_link");
        Eigen::Quaterniond actual(transform.rotation());
        actual.normalize();
        largest_orientation_deviation = std::max(
            largest_orientation_deviation,
            expected.angularDistance(actual));

        // The two fingers open along tcp_link local Y. Keeping this axis
        // aligned with base_link +Z keeps the physical gripper vertical.
        smallest_opening_axis_vertical_alignment = std::min(
            smallest_opening_axis_vertical_alignment,
            transform.rotation()(2, 1));
    }

    const double minimum_vertical_alignment =
        std::cos(maximum_vertical_tilt);
    RCLCPP_INFO(
        rclcpp::get_logger("pick_takeaway_bag"),
        "Vertical carry orientation check: maximum TCP deviation=%.4f "
        "rad (limit=%.4f), minimum local-Y/base-Z alignment=%.5f "
        "(limit=%.5f), vertical-axis rotation=%s.",
        largest_orientation_deviation,
        maximum_orientation_deviation,
        smallest_opening_axis_vertical_alignment,
        minimum_vertical_alignment,
        allow_vertical_axis_rotation ? "allowed" : "restricted");

    const bool full_orientation_limit_violated =
        !allow_vertical_axis_rotation &&
        largest_orientation_deviation >
            maximum_orientation_deviation + 1.0e-6;
    if (full_orientation_limit_violated ||
        smallest_opening_axis_vertical_alignment <
            minimum_vertical_alignment - 1.0e-6)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Refusing the carry trajectory because the gripper would "
            "violate the configured vertical carry policy.");
        return false;
    }

    return true;
}

static bool trajectoryMaintainsDownwardReleaseFingertips(
    MoveGroupInterface& group,
    const moveit_msgs::msg::RobotTrajectory& trajectory,
    const tf2::Vector3& platform_normal,
    double minimum_downward_angle)
{
    const auto reference_state = group.getCurrentState(2.0);
    if (!reference_state || platform_normal.length2() < 1.0e-12)
    {
        return false;
    }

    robot_trajectory::RobotTrajectory decoded(
        group.getRobotModel(),
        group.getName());
    decoded.setRobotTrajectoryMsg(*reference_state, trajectory);
    if (decoded.empty())
    {
        return false;
    }

    const Eigen::Vector3d normal(
        platform_normal.x(),
        platform_normal.y(),
        platform_normal.z());
    double minimum_fingertip_downward_component = 1.0;
    double minimum_opening_axis_alignment = 1.0;
    for (std::size_t index = 0;
         index < decoded.getWayPointCount();
         ++index)
    {
        const Eigen::Isometry3d& transform =
            decoded.getWayPoint(index).getGlobalLinkTransform(
                "tcp_link");
        minimum_fingertip_downward_component = std::min(
            minimum_fingertip_downward_component,
            -normal.dot(transform.rotation().col(2)));
        minimum_opening_axis_alignment = std::min(
            minimum_opening_axis_alignment,
            normal.dot(transform.rotation().col(1)));
    }

    const double required_downward_component =
        std::sin(minimum_downward_angle);
    const double required_opening_axis_alignment =
        std::cos(minimum_downward_angle + 0.03);
    RCLCPP_INFO(
        rclcpp::get_logger("pick_takeaway_bag"),
        "Release fingertip check: minimum downward local-Z/platform-normal "
        "component=%.5f (required %.5f), minimum vertical opening-axis "
        "alignment=%.5f (required %.5f).",
        minimum_fingertip_downward_component,
        required_downward_component,
        minimum_opening_axis_alignment,
        required_opening_axis_alignment);
    return minimum_fingertip_downward_component >=
            required_downward_component - 1.0e-4 &&
        minimum_opening_axis_alignment >=
            required_opening_axis_alignment - 1.0e-4;
}

static std::optional<CarryTrajectoryMetrics> evaluateCarryTrajectory(
    MoveGroupInterface& group,
    const moveit_msgs::msg::RobotTrajectory& trajectory)
{
    const auto& joint_trajectory = trajectory.joint_trajectory;
    if (joint_trajectory.points.empty())
    {
        return std::nullopt;
    }

    std::vector<std::size_t> arm_indices;
    arm_indices.reserve(6);
    for (int joint = 1; joint <= 6; ++joint)
    {
        const std::string name = "joint" + std::to_string(joint);
        const auto iterator = std::find(
            joint_trajectory.joint_names.begin(),
            joint_trajectory.joint_names.end(),
            name);
        if (iterator == joint_trajectory.joint_names.end())
        {
            return std::nullopt;
        }
        arm_indices.push_back(static_cast<std::size_t>(std::distance(
            joint_trajectory.joint_names.begin(),
            iterator)));
    }

    const std::size_t joint6_index = arm_indices.back();
    if (joint6_index >=
        joint_trajectory.points.front().positions.size())
    {
        return std::nullopt;
    }

    CarryTrajectoryMetrics metrics;
    metrics.joint6_start =
        joint_trajectory.points.front().positions[joint6_index];
    metrics.joint6_end = metrics.joint6_start;

    const auto reference_state = group.getCurrentState(2.0);
    if (!reference_state)
    {
        return std::nullopt;
    }
    robot_trajectory::RobotTrajectory decoded(
        group.getRobotModel(),
        group.getName());
    decoded.setRobotTrajectoryMsg(*reference_state, trajectory);
    if (decoded.empty())
    {
        return std::nullopt;
    }

    for (std::size_t point_index = 0;
         point_index < joint_trajectory.points.size();
         ++point_index)
    {
        const auto& point = joint_trajectory.points[point_index];
        if (joint6_index >= point.positions.size())
        {
            return std::nullopt;
        }
        metrics.joint6_end = point.positions[joint6_index];
        metrics.maximum_joint6_delta = std::max(
            metrics.maximum_joint6_delta,
            std::abs(
                metrics.joint6_end - metrics.joint6_start));
        if (joint6_index < point.velocities.size())
        {
            metrics.maximum_joint6_velocity = std::max(
                metrics.maximum_joint6_velocity,
                std::abs(point.velocities[joint6_index]));
        }
        if (joint6_index < point.accelerations.size())
        {
            metrics.maximum_joint6_acceleration = std::max(
                metrics.maximum_joint6_acceleration,
                std::abs(point.accelerations[joint6_index]));
        }

        if (point_index > 0)
        {
            const auto& previous =
                joint_trajectory.points[point_index - 1];
            for (const std::size_t index : arm_indices)
            {
                if (index >= point.positions.size() ||
                    index >= previous.positions.size())
                {
                    return std::nullopt;
                }
                metrics.total_joint_motion += std::abs(
                    point.positions[index] -
                    previous.positions[index]);
            }
        }
    }

    for (std::size_t index = 0;
         index < decoded.getWayPointCount();
         ++index)
    {
        const Eigen::Isometry3d& transform =
            decoded.getWayPoint(index).getGlobalLinkTransform(
                "tcp_link");
        metrics.minimum_vertical_alignment = std::min(
            metrics.minimum_vertical_alignment,
            transform.rotation()(2, 1));
    }
    metrics.maximum_vertical_tilt = std::acos(std::clamp(
        metrics.minimum_vertical_alignment,
        -1.0,
        1.0));
    metrics.endpoint_tcp_y = decoded.getLastWayPoint()
        .getGlobalLinkTransform("tcp_link").translation().y();
    return metrics;
}

static bool moveCartesian(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& target,
    double minimum_fraction = 0.95,
    double velocity_scaling_factor = 1.0,
    double acceleration_scaling_factor = 1.0)
{
    moveit_msgs::msg::RobotTrajectory trajectory;
    if (!planCartesian(
            group,
            target,
            trajectory,
            minimum_fraction,
            velocity_scaling_factor,
            acceleration_scaling_factor))
    {
        return false;
    }

    const bool executed =
        group.execute(trajectory) ==
        moveit::core::MoveItErrorCode::SUCCESS;

    group.stop();
    return executed;
}

static geometry_msgs::msg::Pose interpolatePose(
    const geometry_msgs::msg::Pose& start,
    const geometry_msgs::msg::Pose& target,
    double fraction)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x =
        start.position.x +
        fraction * (target.position.x - start.position.x);
    pose.position.y =
        start.position.y +
        fraction * (target.position.y - start.position.y);
    pose.position.z =
        start.position.z +
        fraction * (target.position.z - start.position.z);

    tf2::Quaternion start_quaternion;
    tf2::Quaternion target_quaternion;
    tf2::fromMsg(start.orientation, start_quaternion);
    tf2::fromMsg(target.orientation, target_quaternion);
    start_quaternion.normalize();
    target_quaternion.normalize();

    tf2::Quaternion interpolated =
        start_quaternion.slerp(target_quaternion, fraction);
    interpolated.normalize();
    pose.orientation = tf2::toMsg(interpolated);
    return pose;
}

static std::vector<double> insertionDepthCandidates(
    double requested_depth,
    double minimum_depth,
    double fallback_step)
{
    std::vector<double> candidates;
    double depth = requested_depth;
    while (depth > minimum_depth + 1.0e-9)
    {
        candidates.push_back(depth);
        depth -= fallback_step;
    }
    if (candidates.empty() ||
        std::abs(candidates.back() - minimum_depth) > 1.0e-9)
    {
        candidates.push_back(minimum_depth);
    }
    return candidates;
}

static double minimumPhysicalJointMargin(
    const std::map<std::string, double>& target)
{
    double minimum_margin = std::numeric_limits<double>::infinity();
    for (const auto& [joint_name, limits] :
         physicalPiperJointLimits())
    {
        const auto value = target.find(joint_name);
        if (value == target.end())
        {
            return -std::numeric_limits<double>::infinity();
        }
        minimum_margin = std::min(
            minimum_margin,
            std::min(
                value->second - limits.first,
                limits.second - value->second));
    }
    return minimum_margin;
}

static bool planDynamicPlanarCarry(
    MoveGroupInterface& arm,
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<
        moveit_msgs::srv::GetPositionIK>::SharedPtr& ik_client,
    const geometry_msgs::msg::Pose& grasp_pose,
    double bag_ground_z,
    double minimum_transport_bag_ground_z,
    const std::vector<std::string>& arm_joint_names,
    const std::vector<double>& carry_reference_joints,
    const std::map<std::string, double>& carry_reference_target,
    double orientation_tilt_range,
    double orientation_tilt_step,
    double joint6_target,
    double joint6_target_tolerance,
    double maximum_abs_tcp_y,
    double ik_timeout_seconds,
    double minimum_joint_limit_margin,
    double maximum_total_joint_motion,
    double maximum_joint6_delta,
    double maximum_joint6_velocity,
    double maximum_joint6_acceleration,
    double maximum_tcp_radius,
    double minimum_tcp_z,
    double maximum_tcp_z,
    MoveGroupInterface::Plan& selected_plan,
    std::map<std::string, double>& selected_target,
    CarryTrajectoryMetrics& selected_metrics)
{
    if (!ik_client->wait_for_service(5s))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "MoveIt /compute_ik service is unavailable for dynamic carry.");
        return false;
    }

    auto reference_state = arm.getCurrentState(2.0);
    if (!reference_state)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Cannot construct the dynamic carry region without a current "
            "robot state.");
        return false;
    }
    const auto* joint_model_group =
        reference_state->getJointModelGroup(arm.getName());
    if (!joint_model_group)
    {
        return false;
    }
    reference_state->setJointGroupPositions(
        joint_model_group,
        carry_reference_joints);
    reference_state->update();
    const Eigen::Isometry3d& reference_transform =
        reference_state->getGlobalLinkTransform("tcp_link");

    geometry_msgs::msg::Pose carry_pose;
    carry_pose.position.x = reference_transform.translation().x();
    carry_pose.position.y = reference_transform.translation().y();
    carry_pose.position.z = reference_transform.translation().z();
    const double tcp_radius = std::hypot(
        carry_pose.position.x,
        carry_pose.position.y);
    const double grasp_handle_height =
        grasp_pose.position.z - bag_ground_z;
    const double carry_bag_ground_z =
        carry_pose.position.z - grasp_handle_height;
    if (tcp_radius > maximum_tcp_radius ||
        carry_pose.position.z < minimum_tcp_z ||
        carry_pose.position.z > maximum_tcp_z ||
        carry_bag_ground_z < minimum_transport_bag_ground_z)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Dynamic carry reference violates the mobile-base stability "
            "envelope: TCP radius=%.3f m (max=%.3f), z=%.3f m "
            "(range %.3f..%.3f), predicted bag-bottom z=%.3f m "
            "(min=%.3f).",
            tcp_radius,
            maximum_tcp_radius,
            carry_pose.position.z,
            minimum_tcp_z,
            maximum_tcp_z,
            carry_bag_ground_z,
            minimum_transport_bag_ground_z);
        return false;
    }

    if (std::abs(carry_pose.position.y) > maximum_abs_tcp_y)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Dynamic carry reference TCP y=%.3f m is outside the "
            "configured base XOZ-plane band |y|<=%.3f m.",
            carry_pose.position.y,
            maximum_abs_tcp_y);
        return false;
    }

    Eigen::Quaterniond reference_orientation(
        reference_transform.rotation());
    reference_orientation.normalize();
    std::vector<double> tilt_candidates{0.0};
    for (double magnitude = orientation_tilt_step;
         magnitude <= orientation_tilt_range + 1.0e-9;
         magnitude += orientation_tilt_step)
    {
        const double bounded = std::min(
            magnitude, orientation_tilt_range);
        tilt_candidates.push_back(bounded);
        tilt_candidates.push_back(-bounded);
    }

    bool found = false;
    double best_score = std::numeric_limits<double>::infinity();
    double selected_tilt = 0.0;
    for (std::size_t candidate_index = 0;
         candidate_index < tilt_candidates.size();
         ++candidate_index)
    {
        const double tilt = tilt_candidates[candidate_index];
        std::optional<std::map<std::string, double>> target;
        if (candidate_index == 0)
        {
            // The taught compact posture already has joint6=+pi/2 and its
            // TCP lies within a few millimetres of the base XOZ plane.  Use
            // it directly before asking IK to alter any wrist orientation.
            target = carry_reference_target;
        }
        else
        {
            const Eigen::Quaterniond candidate_orientation =
                reference_orientation * Eigen::Quaterniond(
                    Eigen::AngleAxisd(
                        tilt, Eigen::Vector3d::UnitX()));
            carry_pose.orientation.x = candidate_orientation.x();
            carry_pose.orientation.y = candidate_orientation.y();
            carry_pose.orientation.z = candidate_orientation.z();
            carry_pose.orientation.w = candidate_orientation.w();

            std::map<std::string, double> ik_seed =
                carry_reference_target;
            ik_seed["joint6"] = joint6_target;
            target = requestCollisionAwareIKTarget(
                node,
                ik_client,
                arm.getName(),
                carry_pose,
                "tcp_link",
                ik_seed,
                ik_timeout_seconds);
        }
        if (!target)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Dynamic carry candidate %zu/%zu local-X tilt=%+.3f: no "
                "collision-aware IK.",
                candidate_index + 1,
                tilt_candidates.size(),
                tilt);
            continue;
        }

        const double joint6_error = std::abs(
            target->at("joint6") - joint6_target);
        if (joint6_error > joint6_target_tolerance + 1.0e-6)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Dynamic carry candidate %zu/%zu tilt=%+.3f rejected: "
                "joint6 %.3f differs from target %.3f by %.3f rad "
                "(max %.3f).",
                candidate_index + 1,
                tilt_candidates.size(),
                tilt,
                target->at("joint6"),
                joint6_target,
                joint6_error,
                joint6_target_tolerance);
            continue;
        }

        const double joint_limit_margin =
            minimumPhysicalJointMargin(*target);
        if (joint_limit_margin < minimum_joint_limit_margin)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Dynamic carry candidate %zu/%zu tilt=%+.3f rejected: "
                "joint-limit margin %.3f rad < %.3f rad.",
                candidate_index + 1,
                tilt_candidates.size(),
                tilt,
                joint_limit_margin,
                minimum_joint_limit_margin);
            continue;
        }

        MoveGroupInterface::Plan candidate_plan;
        if (!planJointTarget(
                arm,
                *target,
                candidate_plan))
        {
            continue;
        }
        auto metrics = evaluateCarryTrajectory(
            arm,
            candidate_plan.trajectory_);
        if (!metrics)
        {
            continue;
        }

        metrics->joint6_target_error = joint6_error;
        if (std::abs(metrics->endpoint_tcp_y) >
                maximum_abs_tcp_y + 1.0e-6 ||
            metrics->maximum_joint6_delta >
                maximum_joint6_delta + 1.0e-6 ||
            metrics->maximum_joint6_velocity >
                maximum_joint6_velocity + 1.0e-6 ||
            metrics->maximum_joint6_acceleration >
                maximum_joint6_acceleration + 1.0e-6 ||
            metrics->total_joint_motion >
                maximum_total_joint_motion + 1.0e-6)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Dynamic carry candidate %zu/%zu tilt=%+.3f rejected: "
                "TCP y=%+.3f, joint6 target error/delta/vel/acc="
                "%.3f/%.3f/%.3f/%.3f, joint motion=%.3f.",
                candidate_index + 1,
                tilt_candidates.size(),
                tilt,
                metrics->endpoint_tcp_y,
                metrics->joint6_target_error,
                metrics->maximum_joint6_delta,
                metrics->maximum_joint6_velocity,
                metrics->maximum_joint6_acceleration,
                metrics->total_joint_motion);
            continue;
        }

        double reference_distance = 0.0;
        for (std::size_t index = 0;
             index < arm_joint_names.size();
             ++index)
        {
            reference_distance += std::abs(
                target->at(arm_joint_names[index]) -
                carry_reference_joints[index]);
        }
        const double score =
            30.0 * std::abs(metrics->endpoint_tcp_y) +
            8.0 * metrics->joint6_target_error +
            1.5 * metrics->maximum_joint6_delta +
            0.15 * metrics->total_joint_motion +
            0.10 * reference_distance -
            0.05 * joint_limit_margin;
        RCLCPP_INFO(
            node->get_logger(),
            "Dynamic carry candidate %zu/%zu tilt=%+.3f accepted: "
            "score=%.3f, TCP y=%+.3f, joint6 end/error/delta="
            "%.3f/%.3f/%.3f, margin=%.3f, joint motion=%.3f.",
            candidate_index + 1,
            tilt_candidates.size(),
            tilt,
            score,
            metrics->endpoint_tcp_y,
            metrics->joint6_end,
            metrics->joint6_target_error,
            metrics->maximum_joint6_delta,
            joint_limit_margin,
            metrics->total_joint_motion);
        if (candidate_index == 0 || !found || score < best_score)
        {
            found = true;
            best_score = score;
            selected_tilt = tilt;
            selected_plan = candidate_plan;
            selected_target = *target;
            selected_metrics = *metrics;
        }
        if (candidate_index == 0)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "The taught +pi/2/XOZ carry target has a valid complete "
                "path; no orientation fallback is needed.");
            break;
        }
    }

    if (!found)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "No dynamic +pi/2-wrist planar carry candidate satisfied the "
            "complete mobile-base stability envelope; refusing to close "
            "the gripper.");
        return false;
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Selected dynamic mobile carry target: local-X tilt=%+.3f rad, "
        "TCP (%.3f, %.3f, %.3f), joint6 %.3f -> %.3f rad "
        "(target error=%.3f, max delta=%.3f), total joint motion=%.3f. "
        "The endpoint prioritizes joint6=+pi/2 and the base XOZ plane; "
        "gripper verticality is intentionally not a carry constraint.",
        selected_tilt,
        carry_pose.position.x,
        carry_pose.position.y,
        carry_pose.position.z,
        selected_metrics.joint6_start,
        selected_metrics.joint6_end,
        selected_metrics.joint6_target_error,
        selected_metrics.maximum_joint6_delta,
        selected_metrics.total_joint_motion);
    return true;
}

static bool callTriggerService(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& client,
    const std::string& operation,
    double timeout_seconds = 5.0)
{
    const auto timeout = std::chrono::duration<double>(timeout_seconds);
    if (!client || !client->wait_for_service(timeout))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform perception service for %s is unavailable.",
            operation.c_str());
        return false;
    }
    auto future = client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    if (future.wait_for(timeout) != std::future_status::ready)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform perception %s request timed out.",
            operation.c_str());
        return false;
    }
    const auto response = future.get();
    if (!response || !response->success)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform perception %s failed: %s",
            operation.c_str(),
            response ? response->message.c_str() : "null response");
        return false;
    }
    return true;
}

static bool resetOrRestartPlatformPerceptionAfterMotion(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& reset_client,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& start_client,
    double timeout_seconds = 5.0)
{
    const auto timeout = std::chrono::duration<double>(timeout_seconds);
    if (!reset_client || !reset_client->wait_for_service(timeout))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform perception reset_filter service is unavailable.");
        return false;
    }
    auto future = reset_client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    if (future.wait_for(timeout) != std::future_status::ready)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform perception reset_filter request timed out.");
        return false;
    }
    const auto response = future.get();
    if (response && response->success)
    {
        return true;
    }

    const std::string detail = response
        ? response->message : "null response";
    if (detail.find("inactive") == std::string::npos)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform perception reset_filter failed: %s",
            detail.c_str());
        return false;
    }

    // A marker can enter view during the final part of a direct joint1
    // sweep.  If the detector completes its 12-sample window just before
    // the action result arrives, it becomes inactive before the task can
    // discard those motion-contaminated samples.  Never consume that
    // latched pose: reactivate the detector now that the arm is stationary
    // and require a completely fresh stability window at this viewpoint.
    RCLCPP_WARN(
        node->get_logger(),
        "Platform perception locked while the arm was still moving; "
        "discarding the latched pose and restarting a stationary sample "
        "window at the reached scan viewpoint.");
    return callTriggerService(
        node,
        start_client,
        "restart_after_motion_lock",
        timeout_seconds);
}

enum class DirectJoint1Result
{
    Succeeded,
    UnsafeCandidate,
    ExecutionFailed
};

static std::optional<bool> collisionCheckDirectJoint1Path(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<
        moveit_msgs::srv::GetStateValidity>::SharedPtr& validity_client,
    const std::vector<std::string>& joint_names,
    const std::vector<double>& start,
    double target_joint1,
    double sample_step)
{
    if (!validity_client ||
        !validity_client->wait_for_service(5s))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "MoveIt state-validity service is unavailable; refusing the "
            "direct joint1 platform scan.");
        return std::nullopt;
    }
    if (joint_names.size() != 6 || start.size() != joint_names.size())
    {
        return std::nullopt;
    }

    const double distance = std::abs(target_joint1 - start.front());
    const std::size_t segments = std::max<std::size_t>(
        1,
        static_cast<std::size_t>(std::ceil(distance / sample_step)));
    for (std::size_t segment = 0; segment <= segments; ++segment)
    {
        const double fraction = static_cast<double>(segment) /
            static_cast<double>(segments);
        auto positions = start;
        positions.front() = start.front() +
            fraction * (target_joint1 - start.front());

        auto request = std::make_shared<
            moveit_msgs::srv::GetStateValidity::Request>();
        request->group_name = "arm";
        request->robot_state.is_diff = true;
        request->robot_state.joint_state.header.stamp = node->now();
        request->robot_state.joint_state.name = joint_names;
        request->robot_state.joint_state.position = positions;
        auto future = validity_client->async_send_request(request);
        if (future.wait_for(2s) != std::future_status::ready)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "State-validity check timed out at direct joint1 sample "
                "%zu/%zu.",
                segment,
                segments);
            return std::nullopt;
        }
        const auto response = future.get();
        if (!response || !response->valid)
        {
            RCLCPP_WARN(
                node->get_logger(),
                "Direct joint1 target %.3f rad rejected: collision at "
                "sample %zu/%zu.",
                target_joint1,
                segment,
                segments);
            return false;
        }
    }
    return true;
}

static DirectJoint1Result executeDirectJoint1Target(
    MoveGroupInterface& arm,
    const rclcpp::Node::SharedPtr& node,
    const FollowJointTrajectoryClient::SharedPtr& action_client,
    const rclcpp::Client<
        moveit_msgs::srv::GetStateValidity>::SharedPtr& validity_client,
    const std::vector<std::string>& joint_names,
    double target_joint1,
    double maximum_velocity,
    double maximum_acceleration,
    double collision_sample_step,
    double minimum_joint_limit_margin,
    double goal_tolerance)
{
    const auto current = arm.getCurrentJointValues();
    if (joint_names.size() != 6 || current.size() != joint_names.size())
    {
        return DirectJoint1Result::ExecutionFailed;
    }
    std::map<std::string, double> target;
    for (std::size_t index = 0; index < joint_names.size(); ++index)
    {
        target[joint_names[index]] =
            index == 0 ? target_joint1 : current[index];
    }
    if (minimumPhysicalJointMargin(target) < minimum_joint_limit_margin)
    {
        RCLCPP_WARN(
            node->get_logger(),
            "Direct joint1 target %.3f rad rejected by the %.3f rad "
            "physical-limit margin.",
            target_joint1,
            minimum_joint_limit_margin);
        return DirectJoint1Result::UnsafeCandidate;
    }
    if (std::abs(target_joint1 - current.front()) <= goal_tolerance)
    {
        return DirectJoint1Result::Succeeded;
    }
    const auto collision_free = collisionCheckDirectJoint1Path(
            node,
            validity_client,
            joint_names,
            current,
            target_joint1,
            collision_sample_step);
    if (!collision_free)
    {
        return DirectJoint1Result::ExecutionFailed;
    }
    if (!*collision_free)
    {
        return DirectJoint1Result::UnsafeCandidate;
    }
    if (!action_client || !action_client->wait_for_action_server(5s))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Guarded PiPER arm trajectory bridge is unavailable; refusing "
            "to publish directly to the vendor command topic.");
        return DirectJoint1Result::ExecutionFailed;
    }

    const double distance = std::abs(target_joint1 - current.front());
    // A quintic smoothstep has peak normalized speed 1.875 and peak
    // normalized acceleration about 5.774.  Choose a duration that satisfies
    // both limits, then sample it densely for the guarded SDK bridge.
    const double duration = std::max({
        1.0,
        1.875 * distance / maximum_velocity,
        std::sqrt(5.774 * distance / maximum_acceleration)});
    const std::size_t segments = std::max<std::size_t>(
        10,
        static_cast<std::size_t>(std::ceil(duration / 0.05)));

    FollowJointTrajectory::Goal goal;
    goal.trajectory.joint_names = joint_names;
    goal.trajectory.points.reserve(segments + 1);
    for (std::size_t segment = 0; segment <= segments; ++segment)
    {
        const double fraction = static_cast<double>(segment) /
            static_cast<double>(segments);
        const double fraction2 = fraction * fraction;
        const double fraction3 = fraction2 * fraction;
        const double smooth = fraction3 *
            (10.0 + fraction * (-15.0 + 6.0 * fraction));
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = current;
        point.positions.front() = current.front() +
            smooth * (target_joint1 - current.front());
        point.time_from_start = rclcpp::Duration::from_seconds(
            0.05 + duration * fraction);
        goal.trajectory.points.push_back(std::move(point));
    }
    goal.goal_time_tolerance = rclcpp::Duration::from_seconds(5.0);

    RCLCPP_INFO(
        node->get_logger(),
        "Executing guarded SDK joint1 scan %.3f -> %.3f rad over %.2f s; "
        "joint2-joint6 remain at their measured values.",
        current.front(),
        target_joint1,
        duration);
    const auto goal_future = action_client->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready)
    {
        RCLCPP_ERROR(node->get_logger(), "Direct joint1 goal timed out.");
        return DirectJoint1Result::ExecutionFailed;
    }
    const auto goal_handle = goal_future.get();
    if (!goal_handle)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Guarded SDK bridge rejected the direct joint1 goal.");
        return DirectJoint1Result::ExecutionFailed;
    }
    const auto result_future = action_client->async_get_result(goal_handle);
    if (result_future.wait_for(
            std::chrono::duration<double>(duration + 10.0)) !=
        std::future_status::ready)
    {
        action_client->async_cancel_goal(goal_handle);
        RCLCPP_ERROR(
            node->get_logger(),
            "Direct joint1 execution timed out; cancellation requested.");
        return DirectJoint1Result::ExecutionFailed;
    }
    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED ||
        !result.result ||
        result.result->error_code !=
            FollowJointTrajectory::Result::SUCCESSFUL)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Direct joint1 execution failed in the guarded SDK bridge.");
        return DirectJoint1Result::ExecutionFailed;
    }

    const auto reached = arm.getCurrentJointValues();
    if (reached.size() != current.size() ||
        std::abs(reached.front() - target_joint1) > goal_tolerance)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Direct joint1 feedback did not reach %.3f rad within %.3f "
            "rad.",
            target_joint1,
            goal_tolerance);
        return DirectJoint1Result::ExecutionFailed;
    }
    for (std::size_t index = 1; index < reached.size(); ++index)
    {
        if (std::abs(reached[index] - current[index]) > goal_tolerance)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Direct joint1 scan changed %s by more than %.3f rad.",
                joint_names[index].c_str(),
                goal_tolerance);
            return DirectJoint1Result::ExecutionFailed;
        }
    }
    arm.setStartStateToCurrentState();
    return DirectJoint1Result::Succeeded;
}

static std::optional<geometry_msgs::msg::PoseStamped>
scanForPlatformPose(
    MoveGroupInterface& arm,
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<
        moveit_msgs::srv::GetPositionIK>::SharedPtr& ik_client,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& start_client,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& reset_client,
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr& stop_client,
    const FollowJointTrajectoryClient::SharedPtr& direct_arm_client,
    const rclcpp::Client<
        moveit_msgs::srv::GetStateValidity>::SharedPtr& validity_client,
    PlatformPoseInbox& inbox,
    const std::vector<std::string>& arm_joint_names,
    const std::vector<double>& yaw_offsets,
    const std::vector<double>& tcp_z_offsets,
    const std::vector<double>& tcp_tilt_offsets,
    const std::vector<double>& direct_joint1_offsets,
    const std::string& expected_frame,
    double pose_maximum_age,
    double dwell_seconds,
    double ik_timeout_seconds,
    double minimum_joint_limit_margin,
    double maximum_total_joint_motion,
    double maximum_joint6_delta,
    double maximum_joint6_velocity,
    double maximum_joint6_acceleration,
    double joint6_target,
    double joint6_target_tolerance,
    double direct_joint1_maximum_velocity,
    double direct_joint1_maximum_acceleration,
    double direct_joint1_collision_sample_step,
    double direct_joint1_goal_tolerance)
{
    if (!callTriggerService(node, start_client, "start"))
    {
        return std::nullopt;
    }

    const auto stop_perception = [&]()
    {
        if (!callTriggerService(node, stop_client, "stop"))
        {
            RCLCPP_WARN(
                node->get_logger(),
                "Platform detector could not be stopped cleanly.");
        }
    };

    const auto carry_joints = arm.getCurrentJointValues();
    if (carry_joints.size() != arm_joint_names.size())
    {
        stop_perception();
        return std::nullopt;
    }
    if (std::abs(carry_joints[5] - joint6_target) >
        joint6_target_tolerance + 1.0e-6)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Platform search refused: measured joint6 %.3f rad is not "
            "within %.3f rad of the required +pi/2 direction %.3f rad.",
            carry_joints[5],
            joint6_target_tolerance,
            joint6_target);
        stop_perception();
        return std::nullopt;
    }
    std::map<std::string, double> carry_target;
    for (std::size_t index = 0; index < arm_joint_names.size(); ++index)
    {
        carry_target[arm_joint_names[index]] = carry_joints[index];
    }

    const geometry_msgs::msg::Pose scan_reference =
        arm.getCurrentPose("tcp_link").pose;
    tf2::Quaternion reference_orientation;
    tf2::fromMsg(scan_reference.orientation, reference_orientation);
    if (reference_orientation.length2() < 1.0e-12)
    {
        stop_perception();
        return std::nullopt;
    }
    reference_orientation.normalize();
    const auto acceptable = [&](const CarryTrajectoryMetrics& metrics)
    {
        return metrics.joint6_target_error <=
                joint6_target_tolerance + 1.0e-6 &&
            metrics.maximum_joint6_delta <=
                maximum_joint6_delta + 1.0e-6 &&
            metrics.maximum_joint6_velocity <=
                maximum_joint6_velocity + 1.0e-6 &&
            metrics.maximum_joint6_acceleration <=
                maximum_joint6_acceleration + 1.0e-6 &&
            metrics.total_joint_motion <=
                maximum_total_joint_motion + 1.0e-6;
    };
    const auto return_to_carry = [&]()
    {
        MoveGroupInterface::Plan return_plan;
        bool returned = planJointTarget(arm, carry_target, return_plan);
        auto return_metrics = returned
            ? evaluateCarryTrajectory(arm, return_plan.trajectory_)
            : std::nullopt;
        if (return_metrics)
        {
            return_metrics->joint6_target_error = std::abs(
                return_metrics->joint6_end - joint6_target);
        }
        returned = returned && return_metrics && acceptable(*return_metrics) &&
            arm.execute(return_plan) ==
                moveit::core::MoveItErrorCode::SUCCESS;
        arm.stop();
        arm.setStartStateToCurrentState();
        return returned;
    };

    for (std::size_t index = 0; index < yaw_offsets.size(); ++index)
    {
        const double offset = yaw_offsets[index];
        const double z_offset = tcp_z_offsets[index];
        const double tilt_offset = tcp_tilt_offsets[index];
        if (std::abs(offset) > 1.0e-6 ||
            std::abs(z_offset) > 1.0e-6 ||
            std::abs(tilt_offset) > 1.0e-6)
        {
            geometry_msgs::msg::Pose target_pose = scan_reference;
            target_pose.position.z += z_offset;
            tf2::Quaternion base_yaw;
            base_yaw.setRPY(0.0, 0.0, offset);
            tf2::Quaternion local_camera_tilt;
            local_camera_tilt.setRPY(tilt_offset, 0.0, 0.0);
            tf2::Quaternion target_orientation =
                base_yaw * reference_orientation * local_camera_tilt;
            target_orientation.normalize();
            target_pose.orientation = tf2::toMsg(target_orientation);

            const auto current_joints = arm.getCurrentJointValues();
            if (current_joints.size() != arm_joint_names.size())
            {
                stop_perception();
                return std::nullopt;
            }
            std::map<std::string, double> seed;
            for (std::size_t joint = 0;
                 joint < arm_joint_names.size();
                 ++joint)
            {
                seed[arm_joint_names[joint]] = current_joints[joint];
            }
            const auto target = requestCollisionAwareIKTarget(
                node,
                ik_client,
                arm.getName(),
                target_pose,
                "tcp_link",
                seed,
                ik_timeout_seconds);
            if (!target ||
                std::abs(target->at("joint6") - joint6_target) >
                    joint6_target_tolerance + 1.0e-6 ||
                minimumPhysicalJointMargin(*target) <
                    minimum_joint_limit_margin)
            {
                RCLCPP_WARN(
                    node->get_logger(),
                    "Skipping platform scan yaw/z/tilt offset "
                    "%+.3f/%+.3f/%+.3f: no safe +pi/2-wrist IK.",
                    offset,
                    z_offset,
                    tilt_offset);
                continue;
            }

            MoveGroupInterface::Plan scan_plan;
            if (!planJointTarget(arm, *target, scan_plan))
            {
                continue;
            }
            auto metrics = evaluateCarryTrajectory(
                arm, scan_plan.trajectory_);
            if (metrics)
            {
                metrics->joint6_target_error = std::abs(
                    metrics->joint6_end - joint6_target);
            }
            if (!metrics || !acceptable(*metrics))
            {
                RCLCPP_WARN(
                    node->get_logger(),
                    "Skipping platform scan yaw/z/tilt offset "
                    "%+.3f/%+.3f/%+.3f because the loaded-arm path "
                    "violates the carry envelope.",
                    offset,
                    z_offset,
                    tilt_offset);
                continue;
            }

            RCLCPP_INFO(
                node->get_logger(),
                "Platform scan %zu/%zu: executing nonvertical "
                "camera-aware yaw/z/tilt offsets %+.3f rad/%+.3f m/"
                "%+.3f rad while keeping joint6 near +pi/2. Positive "
                "local-X tilt points the eye-in-hand camera farther down "
                "toward the 390 mm platform.",
                index + 1,
                yaw_offsets.size(),
                offset,
                z_offset,
                tilt_offset);
            if (arm.execute(scan_plan) !=
                moveit::core::MoveItErrorCode::SUCCESS)
            {
                arm.stop();
                stop_perception();
                return std::nullopt;
            }
            arm.stop();
        }

        const auto joint1_reference = arm.getCurrentJointValues();
        if (joint1_reference.size() != arm_joint_names.size())
        {
            stop_perception();
            return std::nullopt;
        }
        for (std::size_t joint1_index = 0;
             joint1_index < direct_joint1_offsets.size();
             ++joint1_index)
        {
            const double joint1_offset =
                direct_joint1_offsets[joint1_index];
            const double joint1_target =
                joint1_reference.front() + joint1_offset;
            if (std::abs(joint1_offset) > 1.0e-6)
            {
                const auto direct_result = executeDirectJoint1Target(
                    arm,
                    node,
                    direct_arm_client,
                    validity_client,
                    arm_joint_names,
                    joint1_target,
                    direct_joint1_maximum_velocity,
                    direct_joint1_maximum_acceleration,
                    direct_joint1_collision_sample_step,
                    minimum_joint_limit_margin,
                    direct_joint1_goal_tolerance);
                if (direct_result == DirectJoint1Result::UnsafeCandidate)
                {
                    RCLCPP_WARN(
                        node->get_logger(),
                        "Skipping direct platform joint1 offset %+.3f rad "
                        "because its sampled path is unsafe.",
                        joint1_offset);
                    continue;
                }
                if (direct_result == DirectJoint1Result::ExecutionFailed)
                {
                    stop_perception();
                    return std::nullopt;
                }
            }

            RCLCPP_INFO(
                node->get_logger(),
                "Platform joint1 scan %zu/%zu at base scan %zu/%zu: "
                "SDK target offset %+.3f rad. MoveIt planning is not used "
                "for this single-axis sweep.",
                joint1_index + 1,
                direct_joint1_offsets.size(),
                index + 1,
                yaw_offsets.size(),
                joint1_offset);
            inbox.clear();
            if (!resetOrRestartPlatformPerceptionAfterMotion(
                    node,
                    reset_client,
                    start_client))
            {
                stop_perception();
                return std::nullopt;
            }
            const auto deadline = std::chrono::steady_clock::now() +
                std::chrono::duration<double>(dwell_seconds);
            while (rclcpp::ok() &&
                   std::chrono::steady_clock::now() < deadline)
            {
                const auto pose = inbox.takeFresh(
                    node->now(), expected_frame, pose_maximum_age);
                if (pose)
                {
                    const auto accepted_pose = *pose;
                    stop_perception();
                    RCLCPP_INFO(
                        node->get_logger(),
                        "Unique platform marker 582 accepted at base scan "
                        "%zu/%zu, direct joint1 scan %zu/%zu.",
                        index + 1,
                        yaw_offsets.size(),
                        joint1_index + 1,
                        direct_joint1_offsets.size());
                    const auto joint1_return_result =
                        executeDirectJoint1Target(
                            arm,
                            node,
                            direct_arm_client,
                            validity_client,
                            arm_joint_names,
                            joint1_reference.front(),
                            direct_joint1_maximum_velocity,
                            direct_joint1_maximum_acceleration,
                            direct_joint1_collision_sample_step,
                            minimum_joint_limit_margin,
                            direct_joint1_goal_tolerance);
                    if (joint1_return_result !=
                        DirectJoint1Result::Succeeded)
                    {
                        RCLCPP_ERROR(
                            node->get_logger(),
                            "Platform was localized, but joint1 could not "
                            "safely retrace to its base-scan reference; "
                            "holding the payload at the current pose.");
                        return std::nullopt;
                    }
                    RCLCPP_INFO(
                        node->get_logger(),
                        "Platform pose latched in base_link. Retracting "
                        "from the scan viewpoint to the compact dynamic "
                        "carry pose before the perceived platform collision "
                        "model is inserted.");
                    if (!return_to_carry())
                    {
                        RCLCPP_ERROR(
                            node->get_logger(),
                            "Platform was localized, but the loaded arm "
                            "could not safely return from the scan viewpoint "
                            "to the dynamic carry pose; holding the payload.");
                        return std::nullopt;
                    }
                    return accepted_pose;
                }
                std::this_thread::sleep_for(20ms);
            }
        }

        const auto return_result = executeDirectJoint1Target(
            arm,
            node,
            direct_arm_client,
            validity_client,
            arm_joint_names,
            joint1_reference.front(),
            direct_joint1_maximum_velocity,
            direct_joint1_maximum_acceleration,
            direct_joint1_collision_sample_step,
            minimum_joint_limit_margin,
            direct_joint1_goal_tolerance);
        if (return_result != DirectJoint1Result::Succeeded)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Could not return joint1 to the current base-scan "
                "reference; preserving the payload at the current pose.");
            stop_perception();
            return std::nullopt;
        }
    }

    RCLCPP_WARN(
        node->get_logger(),
        "Platform marker scan exhausted; returning to the dynamic carry "
        "pose while preserving the gripper hold.");
    const bool returned = return_to_carry();
    stop_perception();
    if (!returned)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Could not safely return from the platform scan; holding the "
            "payload at the current pose.");
    }
    return std::nullopt;
}

static bool moveCartesianInSegments(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& start,
    const geometry_msgs::msg::Pose& target,
    int segment_count,
    const std::string& motion_name,
    double velocity_scaling_factor = 1.0,
    double acceleration_scaling_factor = 1.0,
    double minimum_fraction = 0.95)
{
    for (int segment = 1; segment <= segment_count; ++segment)
    {
        const double fraction =
            static_cast<double>(segment) /
            static_cast<double>(segment_count);
        const auto waypoint =
            interpolatePose(start, target, fraction);

        RCLCPP_INFO(
            rclcpp::get_logger("pick_takeaway_bag"),
            "%s segment %d/%d: TCP z=%.3f",
            motion_name.c_str(),
            segment,
            segment_count,
            waypoint.position.z);

        if (!moveCartesian(
                group,
                waypoint,
                minimum_fraction,
                velocity_scaling_factor,
                acceleration_scaling_factor))
        {
            RCLCPP_WARN(
                rclcpp::get_logger("pick_takeaway_bag"),
                "%s segment %d/%d was rejected; refreshing the current "
                "joint state and retrying once.",
                motion_name.c_str(),
                segment,
                segment_count);
            std::this_thread::sleep_for(250ms);

            if (!moveCartesian(
                    group,
                    waypoint,
                    minimum_fraction,
                    velocity_scaling_factor,
                    acceleration_scaling_factor))
            {
                return false;
            }
        }

        // Let the 50 Hz joint-state monitor observe the controller endpoint
        // before computing the next segment. Without this short settling
        // window, MoveIt can reject the next trajectory at joint6 even after
        // the controller reported success.
        if (segment < segment_count)
        {
            std::this_thread::sleep_for(250ms);
        }
    }

    return true;
}

static bool setGripperPosition(
    MoveGroupInterface& gripper,
    double joint7_position,
    double velocity_scale,
    double acceleration_scale)
{
    gripper.stop();
    gripper.setStartStateToCurrentState();
    gripper.setMaxVelocityScalingFactor(velocity_scale);
    gripper.setMaxAccelerationScalingFactor(acceleration_scale);

    const std::map<std::string, double> target{
        {"joint7", joint7_position}
    };

    if (!gripper.setJointValueTarget(target))
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Invalid joint7 target %.5f.",
            joint7_position);
        return false;
    }

    MoveGroupInterface::Plan plan;

    if (gripper.plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        return false;
    }

    const bool executed =
        gripper.execute(plan) ==
        moveit::core::MoveItErrorCode::SUCCESS;

    gripper.stop();
    return executed;
}

static bool attachTakeawayBagToMoveIt(
    moveit::planning_interface::PlanningSceneInterface& scene,
    const geometry_msgs::msg::Pose& base_to_tcp_pose,
    double bag_x,
    double bag_y,
    double bag_ground_z,
    double bag_yaw,
    double bag_length,
    double bag_depth,
    double bag_height,
    double handle_outer_width,
    double handle_diameter,
    double handle_mount_overlap)
{
    moveit_msgs::msg::AttachedCollisionObject attached;

    attached.link_name = "tcp_link";
    attached.object.header.frame_id = "tcp_link";
    attached.object.id = "takeaway_bag";

    tf2::Quaternion tcp_orientation;
    tf2::fromMsg(base_to_tcp_pose.orientation, tcp_orientation);
    if (tcp_orientation.length2() < 1.0e-12)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Cannot attach the takeaway bag: measured TCP orientation "
            "has zero norm.");
        return false;
    }
    tcp_orientation.normalize();
    const tf2::Transform base_to_tcp(
        tcp_orientation,
        tf2::Vector3(
            base_to_tcp_pose.position.x,
            base_to_tcp_pose.position.y,
            base_to_tcp_pose.position.z));
    const auto pose_in_tcp = [&](const geometry_msgs::msg::Pose& base_pose)
    {
        tf2::Quaternion base_orientation;
        tf2::fromMsg(base_pose.orientation, base_orientation);
        base_orientation.normalize();
        const tf2::Transform base_to_primitive(
            base_orientation,
            tf2::Vector3(
                base_pose.position.x,
                base_pose.position.y,
                base_pose.position.z));
        const tf2::Transform tcp_to_primitive =
            base_to_tcp.inverseTimes(base_to_primitive);
        geometry_msgs::msg::Pose local_pose;
        local_pose.position.x = tcp_to_primitive.getOrigin().x();
        local_pose.position.y = tcp_to_primitive.getOrigin().y();
        local_pose.position.z = tcp_to_primitive.getOrigin().z();
        local_pose.orientation = tf2::toMsg(
            tcp_to_primitive.getRotation());
        return local_pose;
    };

    shape_msgs::msg::SolidPrimitive body;
    body.type = shape_msgs::msg::SolidPrimitive::BOX;
    body.dimensions = {
        bag_length,
        bag_depth,
        bag_height
    };

    geometry_msgs::msg::Pose body_pose;
    body_pose.position.x = bag_x;
    body_pose.position.y = bag_y;
    body_pose.position.z =
        bag_ground_z + bag_height / 2.0;
    tf2::Quaternion bag_orientation;
    bag_orientation.setRPY(0.0, 0.0, bag_yaw);
    bag_orientation.normalize();
    body_pose.orientation = tf2::toMsg(bag_orientation);

    attached.object.primitives.push_back(body);
    attached.object.primitive_poses.push_back(pose_in_tcp(body_pose));

    /*
     * Match the SDF handle with nine overlapping cylinder chords. An odd
     * segment count leaves a horizontal chord centred at the arch apex for
     * the gripper to pinch across its transverse direction.
     */
    constexpr int handle_segments = 9;
    constexpr double pi = 3.14159265358979323846;
    const double arch_radius = handle_outer_width / 2.0;
    const double cylinder_radius = handle_diameter / 2.0;
    const double arch_center_z =
        bag_ground_z + bag_height +
        cylinder_radius - handle_mount_overlap;

    for (int index = 0; index < handle_segments; ++index)
    {
        const double theta_0 =
            static_cast<double>(index) * pi /
            static_cast<double>(handle_segments);
        const double theta_1 =
            static_cast<double>(index + 1) * pi /
            static_cast<double>(handle_segments);

        const double x_0 = arch_radius * std::cos(theta_0);
        const double x_1 = arch_radius * std::cos(theta_1);
        const double z_0 = arch_center_z + arch_radius * std::sin(theta_0);
        const double z_1 = arch_center_z + arch_radius * std::sin(theta_1);
        const double delta_x = x_1 - x_0;
        const double delta_z = z_1 - z_0;

        shape_msgs::msg::SolidPrimitive segment;
        segment.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
        segment.dimensions = {
            std::hypot(delta_x, delta_z),
            cylinder_radius
        };

        geometry_msgs::msg::Pose segment_pose;
        const double local_x = (x_0 + x_1) / 2.0;
        segment_pose.position.x =
            bag_x + local_x * std::cos(bag_yaw);
        segment_pose.position.y =
            bag_y + local_x * std::sin(bag_yaw);
        segment_pose.position.z = (z_0 + z_1) / 2.0;

        tf2::Quaternion segment_local_orientation;
        segment_local_orientation.setRPY(
            0.0,
            std::atan2(delta_x, delta_z),
            0.0);
        tf2::Quaternion orientation =
            bag_orientation * segment_local_orientation;
        orientation.normalize();
        segment_pose.orientation = tf2::toMsg(orientation);

        attached.object.primitives.push_back(segment);
        attached.object.primitive_poses.push_back(
            pose_in_tcp(segment_pose));
    }

    attached.object.operation =
        moveit_msgs::msg::CollisionObject::ADD;

    attached.touch_links = {
        "tcp_link",
        "gripper_base",
        "link7",
        "link8"
    };

    return scene.applyAttachedCollisionObject(attached);
}

class GripperForceManager
{
public:
    using SwitchController =
        controller_manager_msgs::srv::SwitchController;

    explicit GripperForceManager(
        const rclcpp::Node::SharedPtr& node,
        std::string backend,
        double real_hold_position)
        : node_(node),
          backend_(std::move(backend)),
          real_hold_position_(real_hold_position)
    {
        if (backend_ == "gazebo_effort")
        {
            switch_client_ =
                node_->create_client<SwitchController>(
                    "/controller_manager/switch_controller");

            effort_publisher_ =
                node_->create_publisher<
                    std_msgs::msg::Float64MultiArray>(
                    "/gripper_effort_controller/commands",
                    10);
        }
        else
        {
            real_hold_publisher_ =
                node_->create_publisher<
                    std_msgs::msg::Float64MultiArray>(
                    "/piper_real_trajectory_bridge/gripper_hold_command",
                    10);
        }

        effort_timer_ =
            node_->create_wall_timer(
                20ms,
                [this]()
                {
                    if (effort_enabled_.load())
                    {
                        publishEffort(
                            grasp_force_.load());
                    }
                });
    }

    bool switchToEffortControl()
    {
        effort_enabled_.store(false);

        if (backend_ == "piper_joint_command")
        {
            RCLCPP_INFO(
                node_->get_logger(),
                "Using PiPER joint-command gripper hold backend.");
            return true;
        }

        RCLCPP_INFO(
            node_->get_logger(),
            "Requesting controller switch: "
            "position -> effort");

        return switchControllers(
            {"gripper_effort_controller"},
            {
                "gripper_controller",
                "gripper8_controller"
            });
    }

    bool switchToPositionControl(
        bool release_real_hold = false)
    {
        stopEffort(release_real_hold);
        std::this_thread::sleep_for(100ms);

        if (backend_ == "piper_joint_command")
        {
            return true;
        }

        RCLCPP_INFO(
            node_->get_logger(),
            "Requesting controller switch: "
            "effort -> position");

        return switchControllers(
            {
                "gripper_controller",
                "gripper8_controller"
            },
            {"gripper_effort_controller"});
    }

    void startGrasp(double force)
    {
        const double limited_force =
            std::clamp(
                std::abs(force),
                backend_ == "piper_joint_command" ? 0.5 : 0.0,
                backend_ == "piper_joint_command" ? 3.0 : 10.0);

        grasp_force_.store(limited_force);
        effort_enabled_.store(true);

        publishEffort(limited_force);
    }

    void stopEffort(
        bool release_real_hold = false)
    {
        effort_enabled_.store(false);

        std_msgs::msg::Float64MultiArray command;
        if (backend_ == "piper_joint_command")
        {
            if (!release_real_hold)
            {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "Preserving the latched PiPER gripper hold until a "
                    "validated position trajectory is atomically accepted "
                    "or the object is externally supported.");
                return;
            }
            command.data = {0.0, 0.0, 0.0};
            real_hold_publisher_->publish(command);
        }
        else
        {
            command.data = {0.0, 0.0};
            effort_publisher_->publish(command);
        }
    }

private:
    bool switchControllers(
        const std::vector<std::string>& activate,
        const std::vector<std::string>& deactivate)
    {
        if (!switch_client_->wait_for_service(5s))
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Controller manager switch service unavailable.");
            return false;
        }

        auto request =
            std::make_shared<
                SwitchController::Request>();

        request->activate_controllers = activate;
        request->deactivate_controllers = deactivate;
        request->strictness =
            SwitchController::Request::STRICT;
        request->activate_asap = true;
        request->timeout.sec = 5;
        request->timeout.nanosec = 0;

        auto future =
            switch_client_->async_send_request(
                request);

        if (future.wait_for(6s) !=
            std::future_status::ready)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Controller switching timed out.");
            return false;
        }

        const auto response = future.get();

        if (!response)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "SwitchController returned a null response.");
            return false;
        }

        if (!response->ok)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Controller switching was rejected. "
                "Ensure gripper_effort_controller is loaded inactive.");
            return false;
        }

        RCLCPP_INFO(
            node_->get_logger(),
            "Controller switch succeeded.");

        return true;
    }

    void publishEffort(double force)
    {
        std_msgs::msg::Float64MultiArray command;

        if (backend_ == "piper_joint_command")
        {
            command.data = {
                1.0,
                real_hold_position_,
                force
            };
            real_hold_publisher_->publish(command);
            return;
        }

        /*
         * joint7 向负方向闭合；
         * joint8 向正方向闭合。
         */
        command.data = {
            -force,
             force
        };

        effort_publisher_->publish(command);
    }

    rclcpp::Node::SharedPtr node_;

    std::string backend_;

    double real_hold_position_;

    rclcpp::Client<
        SwitchController>::SharedPtr
            switch_client_;

    rclcpp::Publisher<
        std_msgs::msg::Float64MultiArray>::SharedPtr
            effort_publisher_;

    rclcpp::Publisher<
        std_msgs::msg::Float64MultiArray>::SharedPtr
            real_hold_publisher_;

    rclcpp::TimerBase::SharedPtr
        effort_timer_;

    std::atomic<bool>
        effort_enabled_{false};

    std::atomic<double>
        grasp_force_{0.0};
};

static bool setGazeboGraspLock(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr& client,
    bool attached)
{
    if (!client->wait_for_service(3s))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Gazebo stable-grasp service is unavailable.");
        return false;
    }

    auto request =
        std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = attached;

  auto future = client->async_send_request(request);
    if (future.wait_for(4s) != std::future_status::ready)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Gazebo stable-grasp service timed out.");
        return false;
    }

    const auto response = future.get();
    if (!response || !response->success)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Gazebo stable-grasp request failed: %s",
            response ? response->message.c_str() : "null response");
        return false;
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Gazebo stable-grasp: %s",
        response->message.c_str());
    return true;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    auto node =
        std::make_shared<rclcpp::Node>(
            "pick_takeaway_bag");

    if (!node->has_parameter("use_sim_time"))
    {
        node->declare_parameter<bool>(
            "use_sim_time",
            true);
    }

    const std::string pregrasp_named_target =
        node->declare_parameter<std::string>(
            "pregrasp_named_target",
            "takeaway_bag_pregrasp");

    const bool move_to_named_pregrasp =
        node->declare_parameter<bool>(
            "move_to_named_pregrasp",
            true);

    const double pregrasp_joint2_offset =
        node->declare_parameter<double>(
            "pregrasp_joint2_offset",
            0.0);

    const double pregrasp_joint5_offset =
        node->declare_parameter<double>(
            "pregrasp_joint5_offset",
            0.0);

    const bool enforce_physical_joint_constraints =
        node->declare_parameter<bool>(
            "enforce_physical_joint_constraints",
            false);

    const double physical_joint_limit_inset =
        node->declare_parameter<double>(
            "physical_joint_limit_inset",
            0.0005);

    const bool return_to_zero_before_pick =
        node->declare_parameter<bool>(
            "return_to_zero_before_pick",
            false);

    const std::string zero_named_target =
        node->declare_parameter<std::string>(
            "zero_named_target",
            "zero");

    const bool use_perception_pose =
        node->declare_parameter<bool>(
            "use_perception_pose",
            false);

    const std::string perception_pose_semantics =
        node->declare_parameter<std::string>(
            "perception_pose_semantics",
            "bag_origin");

    const std::string bag_pose_topic =
        node->declare_parameter<std::string>(
            "bag_pose_topic",
            "/takeaway_pick/target_pose");

    const bool use_adaptive_insertion_depth =
        node->declare_parameter<bool>(
            "use_adaptive_insertion_depth",
            false);

    const std::string adaptive_insertion_depth_topic =
        node->declare_parameter<std::string>(
            "adaptive_insertion_depth_topic",
            "/piper_active_observation/insertion_depth");

    const std::vector<double> adaptive_minimum_insertion_depths =
        node->declare_parameter<std::vector<double>>(
            "adaptive_minimum_insertion_depths",
            std::vector<double>{});

    const std::string task_result_topic =
        node->declare_parameter<std::string>(
            "task_result_topic",
            "/takeaway_pick_task/result");

    const std::string bag_pose_frame =
        node->declare_parameter<std::string>(
            "bag_pose_frame",
            "base_link");

    const double bag_pose_timeout =
        node->declare_parameter<double>(
            "bag_pose_timeout",
            10.0);

    const double bag_pose_max_age =
        node->declare_parameter<double>(
            "bag_pose_max_age",
            2.0);

    const double perception_lift_height =
        node->declare_parameter<double>(
            "perception_lift_height",
            0.05);

    const bool perception_use_configured_lift_target =
        node->declare_parameter<bool>(
            "perception_use_configured_lift_target",
            false);

    double bag_x =
        node->declare_parameter<double>(
            "bag_x",
            0.47);

    double bag_y =
        node->declare_parameter<double>(
            "bag_y",
            0.0);

    double bag_ground_z =
        node->declare_parameter<double>(
            "bag_ground_z",
            0.0);

    double bag_yaw =
        node->declare_parameter<double>(
            "bag_yaw",
            1.57079632679);

    std::optional<geometry_msgs::msg::Quaternion>
        perceived_handle_orientation;

    const double workspace_min_x =
        node->declare_parameter<double>(
            "workspace_min_x", -0.55);
    const double workspace_min_y =
        node->declare_parameter<double>(
            "workspace_min_y", -0.55);
    const double workspace_min_z =
        node->declare_parameter<double>(
            "workspace_min_z", -0.10);
    const double workspace_max_x =
        node->declare_parameter<double>(
            "workspace_max_x", 0.90);
    const double workspace_max_y =
        node->declare_parameter<double>(
            "workspace_max_y", 0.55);
    const double workspace_max_z =
        node->declare_parameter<double>(
            "workspace_max_z", 0.75);

    const bool add_mounted_scene_collision =
        node->declare_parameter<bool>(
            "add_mounted_scene_collision", true);

    const bool derive_pickup_platform_z_from_perception =
        node->declare_parameter<bool>(
            "derive_pickup_platform_z_from_perception", false);

    const BoxObstacle go2_body{
        "go2_body_keepout",
        node->declare_parameter<double>("go2_body_x", 0.0),
        node->declare_parameter<double>("go2_body_y", 0.0),
        node->declare_parameter<double>("go2_body_z", -0.12),
        node->declare_parameter<double>("go2_body_size_x", 0.3762),
        node->declare_parameter<double>("go2_body_size_y", 0.0935),
        node->declare_parameter<double>("go2_body_size_z", 0.114)
    };

    const CylinderObstacle mount{
        "piper_mount_keepout",
        node->declare_parameter<double>("mount_x", 0.0),
        node->declare_parameter<double>("mount_y", 0.0),
        node->declare_parameter<double>("mount_z", -0.033),
        node->declare_parameter<double>("mount_radius", 0.055),
        node->declare_parameter<double>("mount_height", 0.060)
    };

    BoxObstacle platform{
        "pickup_platform_surface",
        node->declare_parameter<double>("platform_x", 0.60),
        node->declare_parameter<double>("platform_y", 0.0),
        node->declare_parameter<double>("platform_z", -0.02),
        node->declare_parameter<double>("platform_size_x", 0.45),
        node->declare_parameter<double>("platform_size_y", 0.42),
        node->declare_parameter<double>("platform_size_z", 0.04)
    };

    const BoxObstacle drop_platform{
        "drop_platform_surface",
        node->declare_parameter<double>("drop_platform_x", 0.20),
        node->declare_parameter<double>("drop_platform_y", 0.50),
        node->declare_parameter<double>("drop_platform_z", -0.16),
        node->declare_parameter<double>("drop_platform_size_x", 0.45),
        node->declare_parameter<double>("drop_platform_size_y", 0.42),
        node->declare_parameter<double>("drop_platform_size_z", 0.04)
    };

    const double bag_length =
        node->declare_parameter<double>(
            "bag_length",
            0.25);

    const double bag_depth =
        node->declare_parameter<double>(
            "bag_depth",
            0.0);

    const double bag_height =
        node->declare_parameter<double>(
            "bag_height",
            0.10);

    const double handle_outer_width =
        node->declare_parameter<double>(
            "handle_outer_width",
            0.11);

    const double handle_diameter =
        node->declare_parameter<double>(
            "handle_diameter",
            0.012);

    const double handle_mount_overlap =
        node->declare_parameter<double>(
            "handle_mount_overlap",
            0.001);

    const double grasp_offset_x =
        node->declare_parameter<double>(
            "grasp_offset_x",
            0.0);

    const double grasp_offset_y =
        node->declare_parameter<double>(
            "grasp_offset_y",
            0.0);

    const double grasp_offset_z =
        node->declare_parameter<double>(
            "grasp_offset_z",
            0.0);

    const double grasp_pitch =
        node->declare_parameter<double>(
            "grasp_pitch",
            1.65);

    const double lift_pitch_offset =
        node->declare_parameter<double>(
            "lift_pitch_offset",
            0.0);

    const double wrist_roll =
        node->declare_parameter<double>(
            "wrist_roll",
            1.57079632679);

    const double reference_bag_yaw =
        node->declare_parameter<double>(
            "reference_bag_yaw",
            1.57079632679);

    const double approach_distance =
        node->declare_parameter<double>(
            "approach_distance",
            0.02);

    double grasp_insertion_depth =
        node->declare_parameter<double>(
            "grasp_insertion_depth",
            0.04);

    double minimum_grasp_insertion_depth =
        node->declare_parameter<double>(
            "minimum_grasp_insertion_depth",
            grasp_insertion_depth);

    const double insertion_fallback_step =
        node->declare_parameter<double>(
            "insertion_fallback_step",
            0.002);

    const double cartesian_insertion_required_fraction =
        node->declare_parameter<double>(
            "cartesian_insertion_required_fraction",
            1.0);

    const std::string grasp_target_semantics =
        node->declare_parameter<std::string>(
            "grasp_target_semantics",
            "handle_apex");

    const std::vector<double> aruco_marker_to_handle_quaternion =
        node->declare_parameter<std::vector<double>>(
            "aruco_marker_to_handle_quaternion",
            {0.0, 0.0, 0.0, 1.0});

    const std::vector<double> aruco_tcp_offset_from_handle_xyz =
        node->declare_parameter<std::vector<double>>(
            "aruco_tcp_offset_from_handle_xyz",
            {0.0, 0.0, 0.0});

    const double finger_thickness =
        node->declare_parameter<double>(
            "finger_thickness",
            0.0265);

    const double minimum_gap_clearance =
        node->declare_parameter<double>(
            "minimum_gap_clearance",
            0.005);

    const double inner_finger_gap_bias =
        node->declare_parameter<double>(
            "inner_finger_gap_bias",
            0.0);

    const bool supervised_insertion =
        node->declare_parameter<bool>(
            "supervised_insertion",
            false);

    const bool supervised_close_confirmation =
        node->declare_parameter<bool>(
            "supervised_close_confirmation",
            supervised_insertion);

    const bool autonomous_cartesian_insertion_enabled =
        node->declare_parameter<bool>(
            "autonomous_cartesian_insertion_enabled",
            true);

    const bool alignment_only_grasp =
        node->declare_parameter<bool>(
            "alignment_only_grasp",
            false);

    const bool direct_grasp_without_cartesian_alignment =
        node->declare_parameter<bool>(
            "direct_grasp_without_cartesian_alignment",
            false);

    const double supervised_insertion_step =
        node->declare_parameter<double>(
            "supervised_insertion_step",
            0.005);

    const double supervised_confirmation_timeout =
        node->declare_parameter<double>(
            "supervised_confirmation_timeout",
            600.0);

    /*
     * 抓稳后把袋底提升到固定的 base_link Z。仿真 launch 会把用户配置的
     * 世界坐标目标高度换算到此坐标系，从而避免平台越高、抬升终点也越高。
     */
    double lift_target_bag_ground_z =
        node->declare_parameter<double>(
            "lift_target_bag_ground_z",
            0.12);

    const double lift_velocity_scaling_factor =
        node->declare_parameter<double>(
            "lift_velocity_scaling_factor",
            0.10);

    const double lift_acceleration_scaling_factor =
        node->declare_parameter<double>(
            "lift_acceleration_scaling_factor",
            0.01);

    const double lift_clearance_before_retract =
        node->declare_parameter<double>(
            "lift_clearance_before_retract",
            0.05);

    const double lift_max_tcp_radius =
        node->declare_parameter<double>(
            "lift_max_tcp_radius",
            0.62);

    const int lift_retract_segments =
        node->declare_parameter<int>(
            "lift_retract_segments",
            3);

    const double arm_velocity_scaling_factor =
        node->declare_parameter<double>(
            "arm_velocity_scaling_factor",
            0.5);

    const double arm_acceleration_scaling_factor =
        node->declare_parameter<double>(
            "arm_acceleration_scaling_factor",
            0.03);

    const bool place_after_pick =
        node->declare_parameter<bool>(
            "place_after_pick",
            false);

    const bool return_to_zero_after_pick =
        node->declare_parameter<bool>(
            "return_to_zero_after_pick",
            false);

    const bool return_to_grasp_before_release =
        node->declare_parameter<bool>(
            "return_to_grasp_before_release",
            false);

    const bool retreat_after_pick_only =
        node->declare_parameter<bool>(
            "retreat_after_pick_only",
            false);

    const double place_x =
        node->declare_parameter<double>(
            "place_x",
            0.20);

    const double place_y =
        node->declare_parameter<double>(
            "place_y",
            0.50);

    const double place_ground_z =
        node->declare_parameter<double>(
            "place_ground_z",
            -0.14);

    const double transport_min_bag_ground_z =
        node->declare_parameter<double>(
            "transport_min_bag_ground_z",
            0.10);

    const int place_descent_steps =
        node->declare_parameter<int>(
            "place_descent_steps",
            4);

    const double place_release_clearance =
        node->declare_parameter<double>(
            "place_release_clearance",
            0.02);

    const double pre_release_settle_seconds =
        node->declare_parameter<double>(
            "pre_release_settle_seconds",
            1.0);

    const bool use_preset_place_joints =
        node->declare_parameter<bool>(
            "use_preset_place_joints",
            true);

    const bool perception_guided_place_after_carry =
        node->declare_parameter<bool>(
            "perception_guided_place_after_carry",
            false);

    const std::string platform_pose_topic =
        node->declare_parameter<std::string>(
            "platform_pose_topic",
            "/takeaway_platform/top_center_pose_base");

    const std::string platform_perception_start_service =
        node->declare_parameter<std::string>(
            "platform_perception_start_service",
            "/aruco_platform_pose/start");

    const std::string platform_perception_reset_service =
        node->declare_parameter<std::string>(
            "platform_perception_reset_service",
            "/aruco_platform_pose/reset_filter");

    const std::string platform_perception_stop_service =
        node->declare_parameter<std::string>(
            "platform_perception_stop_service",
            "/aruco_platform_pose/stop");

    const double platform_pose_max_age =
        node->declare_parameter<double>(
            "platform_pose_max_age", 1.0);

    const double platform_scan_dwell_seconds =
        node->declare_parameter<double>(
            "platform_scan_dwell_seconds", 3.0);

    const std::vector<double> platform_scan_yaw_offsets =
        node->declare_parameter<std::vector<double>>(
            "platform_scan_yaw_offsets",
            {0.0, 0.0, 0.0});

    const std::vector<double> platform_scan_tcp_z_offsets =
        node->declare_parameter<std::vector<double>>(
            "platform_scan_tcp_z_offsets",
            {0.0, -0.04, -0.08});

    const std::vector<double> platform_scan_tcp_tilt_offsets =
        node->declare_parameter<std::vector<double>>(
            "platform_scan_tcp_tilt_offsets",
            {0.0, 0.30, 0.60});

    const std::vector<double> platform_direct_joint1_scan_offsets =
        node->declare_parameter<std::vector<double>>(
            "platform_direct_joint1_scan_offsets",
            {0.0, -0.45, 0.45});

    const double platform_direct_joint1_max_velocity =
        node->declare_parameter<double>(
            "platform_direct_joint1_max_velocity", 0.12);

    const double platform_direct_joint1_max_acceleration =
        node->declare_parameter<double>(
            "platform_direct_joint1_max_acceleration", 0.12);

    const double platform_direct_joint1_collision_sample_step =
        node->declare_parameter<double>(
            "platform_direct_joint1_collision_sample_step", 0.04);

    const double platform_direct_joint1_goal_tolerance =
        node->declare_parameter<double>(
            "platform_direct_joint1_goal_tolerance", 0.03);

    const double platform_scan_max_total_joint_motion =
        node->declare_parameter<double>(
            "platform_scan_max_total_joint_motion", 2.50);

    const double platform_scan_joint6_target =
        node->declare_parameter<double>(
            "platform_scan_joint6_target", 1.57079632679);

    const double platform_scan_joint6_target_tolerance =
        node->declare_parameter<double>(
            "platform_scan_joint6_target_tolerance", 0.15);

    const double platform_place_side_approach_distance =
        node->declare_parameter<double>(
            "platform_place_side_approach_distance", 0.08);

    const int platform_place_yaw_candidate_count =
        node->declare_parameter<int>(
            "platform_place_yaw_candidate_count", 24);

    const auto platform_place_offset_fallback_scales =
        node->declare_parameter<std::vector<double>>(
            "platform_place_offset_fallback_scales",
            {1.0, 0.5, 0.0});

    const double platform_place_ik_timeout =
        node->declare_parameter<double>(
            "platform_place_ik_timeout", 0.50);

    const double platform_place_velocity_scaling_factor =
        node->declare_parameter<double>(
            "platform_place_velocity_scaling_factor", 0.04);

    const double platform_place_acceleration_scaling_factor =
        node->declare_parameter<double>(
            "platform_place_acceleration_scaling_factor", 0.004);

    const double platform_support_approach_height =
        node->declare_parameter<double>(
            "platform_support_approach_height", 0.02);

    const int platform_support_descent_steps =
        node->declare_parameter<int>(
            "platform_support_descent_steps", 4);

    const double platform_physical_support_extra_descent =
        node->declare_parameter<double>(
            "platform_physical_support_extra_descent", 0.0);

    const int platform_physical_support_extra_descent_steps =
        node->declare_parameter<int>(
            "platform_physical_support_extra_descent_steps", 6);

    const double platform_physical_support_settle_seconds =
        node->declare_parameter<double>(
            "platform_physical_support_settle_seconds", 1.0);

    const bool platform_remove_pickup_collision_for_support =
        node->declare_parameter<bool>(
            "platform_remove_pickup_collision_for_support", true);

    const double platform_place_max_vertical_tilt =
        node->declare_parameter<double>(
            "platform_place_max_vertical_tilt", 0.65);

    const double platform_release_fingertip_downward_angle =
        node->declare_parameter<double>(
            "platform_release_fingertip_downward_angle", 0.05);

    const double platform_release_minimum_fingertip_downward_angle =
        node->declare_parameter<double>(
            "platform_release_minimum_fingertip_downward_angle", 0.04);

    const double platform_post_release_settle_seconds =
        node->declare_parameter<double>(
            "platform_post_release_settle_seconds", 1.0);

    const double platform_extract_velocity_scaling_factor =
        node->declare_parameter<double>(
            "platform_extract_velocity_scaling_factor", 0.06);

    const double platform_extract_acceleration_scaling_factor =
        node->declare_parameter<double>(
            "platform_extract_acceleration_scaling_factor", 0.012);

    const double platform_release_extract_half_width =
        node->declare_parameter<double>(
            "platform_release_extract_half_width", 0.011);

    const double platform_edge_margin =
        node->declare_parameter<double>(
            "platform_edge_margin", 0.02);

    const double platform_place_offset_x =
        node->declare_parameter<double>(
            "platform_place_offset_x", 0.0);

    const double platform_place_offset_y =
        node->declare_parameter<double>(
            "platform_place_offset_y", 0.0);

    const double perceived_platform_size_x =
        node->declare_parameter<double>(
            "perceived_platform_size_x", 0.0);

    const double perceived_platform_size_y =
        node->declare_parameter<double>(
            "perceived_platform_size_y", 0.0);

    const double perceived_platform_size_z =
        node->declare_parameter<double>(
            "perceived_platform_size_z", 0.0);

    const double max_carry_wrist_rotation =
        node->declare_parameter<double>(
            "max_carry_wrist_rotation",
            0.80);

    const double carry_velocity_scaling_factor =
        node->declare_parameter<double>(
            "carry_velocity_scaling_factor",
            0.04);

    const double carry_acceleration_scaling_factor =
        node->declare_parameter<double>(
            "carry_acceleration_scaling_factor",
            0.004);

    const bool direct_carry_after_grasp =
        node->declare_parameter<bool>(
            "direct_carry_after_grasp",
            false);

    const bool preset_carry_after_grasp =
        node->declare_parameter<bool>(
            "preset_carry_after_grasp",
            false);

    const bool dynamic_carry_target_selection =
        node->declare_parameter<bool>(
            "dynamic_carry_target_selection",
            false);

    const double dynamic_carry_orientation_tilt_range =
        node->declare_parameter<double>(
            "dynamic_carry_orientation_tilt_range",
            0.60);

    const double dynamic_carry_orientation_tilt_step =
        node->declare_parameter<double>(
            "dynamic_carry_orientation_tilt_step",
            0.15);

    const double dynamic_carry_joint6_target =
        node->declare_parameter<double>(
            "dynamic_carry_joint6_target",
            1.57079632679);

    const double dynamic_carry_joint6_target_tolerance =
        node->declare_parameter<double>(
            "dynamic_carry_joint6_target_tolerance",
            0.15);

    const double dynamic_carry_max_abs_tcp_y =
        node->declare_parameter<double>(
            "dynamic_carry_max_abs_tcp_y",
            0.04);

    const double dynamic_carry_ik_timeout =
        node->declare_parameter<double>(
            "dynamic_carry_ik_timeout",
            0.25);

    const double dynamic_carry_min_joint_limit_margin =
        node->declare_parameter<double>(
            "dynamic_carry_min_joint_limit_margin",
            0.10);

    const double dynamic_carry_max_total_joint_motion =
        node->declare_parameter<double>(
            "dynamic_carry_max_total_joint_motion",
            5.0);

    const double dynamic_carry_max_joint6_delta =
        node->declare_parameter<double>(
            "dynamic_carry_max_joint6_delta",
            0.75);

    const double dynamic_carry_max_joint6_velocity =
        node->declare_parameter<double>(
            "dynamic_carry_max_joint6_velocity",
            0.10);

    const double dynamic_carry_max_joint6_acceleration =
        node->declare_parameter<double>(
            "dynamic_carry_max_joint6_acceleration",
            0.65);

    const double dynamic_carry_max_tcp_radius =
        node->declare_parameter<double>(
            "dynamic_carry_max_tcp_radius",
            0.23);

    const double dynamic_carry_min_tcp_z =
        node->declare_parameter<double>(
            "dynamic_carry_min_tcp_z",
            0.40);

    const double dynamic_carry_max_tcp_z =
        node->declare_parameter<double>(
            "dynamic_carry_max_tcp_z",
            0.46);

    const double dynamic_carry_settle_seconds =
        node->declare_parameter<double>(
            "dynamic_carry_settle_seconds",
            1.0);

    const std::vector<double> carry_pose_joints =
        node->declare_parameter<std::vector<double>>(
            "carry_pose_joints",
            {
                0.014897176,
                0.300909000,
               -0.670181036,
                0.000000000,
                0.200658332,
                1.569715784
            });

    const double preset_carry_max_orientation_deviation =
        node->declare_parameter<double>(
            "preset_carry_max_orientation_deviation",
            0.30);

    const bool preset_carry_allow_vertical_axis_rotation =
        node->declare_parameter<bool>(
            "preset_carry_allow_vertical_axis_rotation",
            false);

    const double preset_carry_max_vertical_tilt =
        node->declare_parameter<double>(
            "preset_carry_max_vertical_tilt",
            0.30);

    const double direct_carry_retract_distance =
        node->declare_parameter<double>(
            "direct_carry_retract_distance",
            0.16);

    const double direct_carry_target_tcp_z =
        node->declare_parameter<double>(
            "direct_carry_target_tcp_z",
            0.50);

    const double direct_carry_cartesian_required_fraction =
        node->declare_parameter<double>(
            "direct_carry_cartesian_required_fraction",
            1.0);

    const double direct_carry_max_orientation_deviation =
        node->declare_parameter<double>(
            "direct_carry_max_orientation_deviation",
            0.05);

    const double direct_carry_max_vertical_tilt =
        node->declare_parameter<double>(
            "direct_carry_max_vertical_tilt",
            0.12);

    const double post_lift_joint5_raise_angle =
        node->declare_parameter<double>(
            "post_lift_joint5_raise_angle",
            0.0);

    const std::vector<double> preset_place_high_joints =
        node->declare_parameter<std::vector<double>>(
            "preset_place_high_joints",
            {
                1.190294,
                1.883355,
               -1.279222,
               -0.000014,
               -0.437725,
                1.570815
            });

    const std::vector<double> preset_place_release_joints =
        node->declare_parameter<std::vector<double>>(
            "preset_place_release_joints",
            {
                1.190296,
                2.424946,
               -1.150109,
               -0.000004,
               -1.108429,
                1.570804
            });

    const double place_retreat_distance =
        node->declare_parameter<double>(
            "place_retreat_distance",
            0.03);

    const int place_retreat_steps =
        node->declare_parameter<int>(
            "place_retreat_steps",
            3);

    const double gripper_pregrasp_open =
        node->declare_parameter<double>(
            "gripper_pregrasp_open",
            0.020);

    const double gripper_release_open =
        node->declare_parameter<double>(
            "gripper_release_open",
            0.020);

    const double gripper_open_velocity_scale =
        node->declare_parameter<double>(
            "gripper_open_velocity_scale",
            0.03);

    const double gripper_acceleration_scale =
        node->declare_parameter<double>(
            "gripper_acceleration_scale",
            0.01);

    const double gripper_force =
        node->declare_parameter<double>(
            "gripper_force",
            8.0);

    const double contact_wait_seconds =
        node->declare_parameter<double>(
            "contact_wait_seconds",
            2.0);

    const double hold_after_lift_seconds =
        node->declare_parameter<double>(
            "hold_after_lift_seconds",
            3.0);

    const bool use_gazebo_grasp_lock =
        node->declare_parameter<bool>(
            "use_gazebo_grasp_lock",
            true);

    const std::string gripper_force_backend =
        node->declare_parameter<std::string>(
            "gripper_force_backend",
            "gazebo_effort");

    const double real_gripper_hold_position =
        node->declare_parameter<double>(
            "real_gripper_hold_position",
            0.0);

    /*
     * 先设为false，避免错误的MoveIt附着碰撞体阻止抬升。
     * Gazebo物理夹持成功后再改为true测试。
     */
    const bool attach_moveit_object =
        node->declare_parameter<bool>(
            "attach_moveit_object",
            false);

    if (use_perception_pose)
    {
        if (bag_pose_topic.empty() || bag_pose_frame.empty() ||
            (use_adaptive_insertion_depth &&
             adaptive_insertion_depth_topic.empty()) ||
            (perception_pose_semantics != "bag_origin" &&
             perception_pose_semantics != "handle_apex") ||
            !std::isfinite(bag_pose_timeout) || bag_pose_timeout <= 0.0 ||
            !std::isfinite(bag_pose_max_age) || bag_pose_max_age <= 0.0 ||
            !std::isfinite(perception_lift_height) ||
            perception_lift_height < 0.01 ||
            perception_lift_height > 0.20)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Perception target parameters are invalid.");
            rclcpp::shutdown();
            return 1;
        }

        RCLCPP_INFO(
            node->get_logger(),
            "Waiting for a supervised bag target on %s. Receiving a pose "
            "does not bypass MoveIt planning or the physical trajectory "
            "bridge.",
            bag_pose_topic.c_str());
        const auto perception_target = waitForPerceptionBagTarget(
            node,
            bag_pose_topic,
            bag_pose_frame,
            bag_pose_timeout,
            bag_pose_max_age,
            use_adaptive_insertion_depth,
            adaptive_insertion_depth_topic);
        if (!perception_target)
        {
            rclcpp::shutdown();
            return 1;
        }
        if (perception_pose_semantics == "handle_apex")
        {
            const double model_handle_height =
                bag_height +
                handle_diameter / 2.0 -
                handle_mount_overlap +
                handle_outer_width / 2.0;
            bag_x = perception_target->x;
            bag_y = perception_target->y;
            bag_ground_z =
                perception_target->z -
                model_handle_height;
            RCLCPP_INFO(
                node->get_logger(),
                "Using measured handle-apex target; derived bag origin "
                "for geometry=(%.4f, %.4f, %.4f).",
                bag_x,
                bag_y,
                bag_ground_z);
        }
        else
        {
            bag_x = perception_target->x;
            bag_y = perception_target->y;
            bag_ground_z = perception_target->z;
        }
        bag_yaw = perception_target->yaw;
        perceived_handle_orientation = perception_target->orientation;
        if (use_adaptive_insertion_depth)
        {
            grasp_insertion_depth =
                perception_target->insertion_depth.value();
            const int waypoint =
                perception_target->observation_waypoint;
            if (!adaptive_minimum_insertion_depths.empty())
            {
                if (waypoint < 0 ||
                    static_cast<std::size_t>(waypoint) >=
                        adaptive_minimum_insertion_depths.size())
                {
                    RCLCPP_ERROR(
                        node->get_logger(),
                        "Observation waypoint %d has no configured minimum "
                        "insertion depth.",
                        waypoint);
                    rclcpp::shutdown();
                    return 1;
                }
                minimum_grasp_insertion_depth =
                    adaptive_minimum_insertion_depths[waypoint];
            }
            RCLCPP_INFO(
                node->get_logger(),
                "Using %.3f m adaptive insertion depth selected by "
                "observation waypoint %d; complete-path fallback may "
                "reduce it to %.3f m.",
                grasp_insertion_depth,
                waypoint,
                minimum_grasp_insertion_depth);
        }
        if (perception_use_configured_lift_target)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Using configured bag-bottom lift target Z=%.4f after "
                "visual localization.",
                lift_target_bag_ground_z);
        }
        else
        {
            lift_target_bag_ground_z =
                bag_ground_z + perception_lift_height;
        }

        if (derive_pickup_platform_z_from_perception)
        {
            platform.z = bag_ground_z - platform.size_z / 2.0;
            RCLCPP_INFO(
                node->get_logger(),
                "Derived pickup platform from perceived bag geometry: "
                "surface_z=%.4f, collision_center_z=%.4f.",
                bag_ground_z,
                platform.z);
        }
    }

    const auto valid_joint_target =
        [](const std::vector<double>& values)
        {
            return values.size() == 6 &&
                std::all_of(
                    values.begin(),
                    values.end(),
                    [](double value)
                    {
                        return std::isfinite(value);
                });
        };

    const auto finite_vector =
        [](const std::vector<double>& values, std::size_t size)
        {
            return values.size() == size &&
                std::all_of(
                    values.begin(),
                    values.end(),
                    [](double value)
                    {
                        return std::isfinite(value);
                    });
        };

    const bool valid_marker_relative_tcp_geometry =
        finite_vector(aruco_marker_to_handle_quaternion, 4) &&
        finite_vector(aruco_tcp_offset_from_handle_xyz, 3) &&
        std::inner_product(
            aruco_marker_to_handle_quaternion.begin(),
            aruco_marker_to_handle_quaternion.end(),
            aruco_marker_to_handle_quaternion.begin(),
            0.0) > 1.0e-12 &&
        std::inner_product(
            aruco_tcp_offset_from_handle_xyz.begin(),
            aruco_tcp_offset_from_handle_xyz.end(),
            aruco_tcp_offset_from_handle_xyz.begin(),
            0.0) <= 0.01;

    if (!std::isfinite(pregrasp_joint2_offset) ||
        !std::isfinite(pregrasp_joint5_offset) ||
        std::abs(pregrasp_joint2_offset) > 0.20 ||
        std::abs(pregrasp_joint5_offset) > 0.20 ||
        std::abs(pregrasp_joint2_offset + pregrasp_joint5_offset) > 0.02 ||
        !std::isfinite(bag_x) || !std::isfinite(bag_y) ||
        !std::isfinite(bag_ground_z) || !std::isfinite(bag_yaw) ||
        (derive_pickup_platform_z_from_perception &&
         !use_perception_pose) ||
        bag_x < workspace_min_x || bag_x > workspace_max_x ||
        bag_y < workspace_min_y || bag_y > workspace_max_y ||
        bag_ground_z < workspace_min_z ||
        bag_ground_z > workspace_max_z ||
        bag_length <= 0.0 || bag_depth <= 0.0 || bag_height <= 0.0 ||
        !std::isfinite(approach_distance) ||
        approach_distance < 0.0 || approach_distance > 0.20 ||
        !std::isfinite(grasp_insertion_depth) ||
        ((!alignment_only_grasp &&
          !direct_grasp_without_cartesian_alignment &&
          grasp_insertion_depth < 0.005) ||
         grasp_insertion_depth > 0.05) ||
        !std::isfinite(minimum_grasp_insertion_depth) ||
        ((!alignment_only_grasp &&
          !direct_grasp_without_cartesian_alignment &&
          minimum_grasp_insertion_depth < 0.005) ||
         minimum_grasp_insertion_depth < 0.0) ||
        minimum_grasp_insertion_depth > grasp_insertion_depth ||
        !std::isfinite(insertion_fallback_step) ||
        insertion_fallback_step < 0.001 ||
        insertion_fallback_step > 0.01 ||
        !std::isfinite(cartesian_insertion_required_fraction) ||
        cartesian_insertion_required_fraction < 0.95 ||
        cartesian_insertion_required_fraction > 1.0 ||
        !std::all_of(
            adaptive_minimum_insertion_depths.begin(),
            adaptive_minimum_insertion_depths.end(),
            [](double depth)
            {
                return std::isfinite(depth) &&
                    depth >= 0.005 && depth <= 0.05;
            }) ||
        handle_outer_width <= 0.0 || handle_diameter <= 0.0 ||
        handle_mount_overlap < 0.0 ||
        handle_mount_overlap >= handle_diameter / 2.0 ||
        (grasp_target_semantics != "handle_apex" &&
         grasp_target_semantics != "inner_finger_gap_center" &&
         grasp_target_semantics != "aruco_relative_tcp") ||
        (grasp_target_semantics == "aruco_relative_tcp" &&
         (!use_perception_pose ||
          perception_pose_semantics != "handle_apex" ||
          !valid_marker_relative_tcp_geometry)) ||
        (direct_grasp_without_cartesian_alignment &&
         (alignment_only_grasp || supervised_insertion ||
          autonomous_cartesian_insertion_enabled ||
          use_adaptive_insertion_depth ||
          approach_distance > 1.0e-9 ||
          grasp_insertion_depth > 1.0e-9 ||
          minimum_grasp_insertion_depth > 1.0e-9 ||
          retreat_after_pick_only)) ||
        (!direct_grasp_without_cartesian_alignment &&
         approach_distance < 0.001) ||
        !std::isfinite(finger_thickness) ||
        finger_thickness <= 0.0 || finger_thickness > 0.05 ||
        !std::isfinite(minimum_gap_clearance) ||
        minimum_gap_clearance < 0.0 || minimum_gap_clearance > 0.02 ||
        handle_outer_width / 2.0 - handle_mount_overlap -
            finger_thickness < 2.0 * minimum_gap_clearance ||
        !std::isfinite(inner_finger_gap_bias) ||
        std::abs(inner_finger_gap_bias) > 0.02 ||
        std::abs(inner_finger_gap_bias) + minimum_gap_clearance >
            (handle_outer_width / 2.0 - handle_mount_overlap -
             finger_thickness) / 2.0 ||
        !std::isfinite(supervised_insertion_step) ||
        supervised_insertion_step <= 0.0 ||
        supervised_insertion_step > 0.01 ||
        !std::isfinite(supervised_confirmation_timeout) ||
        supervised_confirmation_timeout < 30.0 ||
        supervised_confirmation_timeout > 3600.0 ||
        workspace_min_x >= workspace_max_x ||
        workspace_min_y >= workspace_max_y ||
        workspace_min_z >= workspace_max_z ||
        go2_body.size_x <= 0.0 ||
        go2_body.size_y <= 0.0 ||
        go2_body.size_z <= 0.0 ||
        mount.radius <= 0.0 || mount.height <= 0.0 ||
        platform.size_x <= 0.0 ||
        platform.size_y <= 0.0 ||
        platform.size_z <= 0.0 ||
        drop_platform.size_x <= 0.0 ||
        drop_platform.size_y <= 0.0 ||
        drop_platform.size_z <= 0.0 ||
        !std::isfinite(lift_target_bag_ground_z) ||
        lift_target_bag_ground_z + 1.0e-6 < bag_ground_z ||
        !std::isfinite(lift_pitch_offset) ||
        std::abs(lift_pitch_offset) > 0.40 ||
        grasp_pitch + lift_pitch_offset <= 0.0 ||
        grasp_pitch + lift_pitch_offset >= 3.14159265359 ||
        lift_velocity_scaling_factor <= 0.0 ||
        lift_velocity_scaling_factor > 1.0 ||
        lift_acceleration_scaling_factor <= 0.0 ||
        lift_acceleration_scaling_factor > 1.0 ||
        !std::isfinite(lift_clearance_before_retract) ||
        lift_clearance_before_retract <= 0.0 ||
        lift_clearance_before_retract > 0.10 ||
        !std::isfinite(lift_max_tcp_radius) ||
        lift_max_tcp_radius <= 0.30 ||
        lift_max_tcp_radius > workspace_max_x ||
        lift_retract_segments <= 0 ||
        arm_velocity_scaling_factor <= 0.0 ||
        arm_velocity_scaling_factor > 1.0 ||
        arm_acceleration_scaling_factor <= 0.0 ||
        arm_acceleration_scaling_factor > 1.0 ||
        place_retreat_distance <= 0.0 ||
        place_descent_steps <= 0 ||
        place_release_clearance < 0.0 ||
        pre_release_settle_seconds < 0.0 ||
        place_retreat_steps <= 0 ||
        !std::isfinite(gripper_pregrasp_open) ||
        gripper_pregrasp_open <= 0.0 ||
        gripper_pregrasp_open > 0.04 ||
        !std::isfinite(gripper_release_open) ||
        std::abs(
            gripper_release_open - gripper_pregrasp_open) > 1.0e-9 ||
        gripper_release_open > 0.04 ||
        (place_after_pick && !perception_guided_place_after_carry &&
         std::hypot(place_x, place_y) < 1.0e-6) ||
        (place_after_pick &&
         (max_carry_wrist_rotation <= 0.0 ||
          carry_velocity_scaling_factor <= 0.0 ||
          carry_velocity_scaling_factor > 1.0 ||
          carry_acceleration_scaling_factor <= 0.0 ||
          carry_acceleration_scaling_factor > 1.0 ||
          post_lift_joint5_raise_angle < 0.0 ||
          post_lift_joint5_raise_angle > 0.60)) ||
        (perception_guided_place_after_carry &&
         (!place_after_pick || !preset_carry_after_grasp ||
          !dynamic_carry_target_selection || use_preset_place_joints ||
          !attach_moveit_object || platform_pose_topic.empty() ||
          platform_perception_start_service.empty() ||
          platform_perception_reset_service.empty() ||
          platform_perception_stop_service.empty() ||
          !std::isfinite(platform_pose_max_age) ||
          platform_pose_max_age <= 0.0 ||
          platform_pose_max_age > 2.0 ||
          !std::isfinite(platform_scan_dwell_seconds) ||
          platform_scan_dwell_seconds < 0.5 ||
          platform_scan_dwell_seconds > 10.0 ||
          platform_scan_yaw_offsets.empty() ||
          platform_scan_yaw_offsets.size() > 9 ||
          platform_scan_tcp_z_offsets.size() !=
              platform_scan_yaw_offsets.size() ||
          platform_scan_tcp_tilt_offsets.size() !=
              platform_scan_yaw_offsets.size() ||
          !std::all_of(
              platform_scan_yaw_offsets.begin(),
              platform_scan_yaw_offsets.end(),
              [](double offset)
              {
                  return std::isfinite(offset) &&
                      std::abs(offset) <= 1.0;
              }) ||
          !std::all_of(
              platform_scan_tcp_z_offsets.begin(),
              platform_scan_tcp_z_offsets.end(),
              [](double offset)
              {
                  return std::isfinite(offset) &&
                      offset >= -0.10 && offset <= 1.0e-6;
              }) ||
          !std::all_of(
              platform_scan_tcp_tilt_offsets.begin(),
              platform_scan_tcp_tilt_offsets.end(),
              [](double offset)
              {
                  return std::isfinite(offset) &&
                      offset >= 0.0 && offset <= 0.75;
              }) ||
          std::abs(platform_scan_yaw_offsets.front()) > 1.0e-6 ||
          std::abs(platform_scan_tcp_z_offsets.front()) > 1.0e-6 ||
          std::abs(platform_scan_tcp_tilt_offsets.front()) > 1.0e-6 ||
          platform_direct_joint1_scan_offsets.empty() ||
          platform_direct_joint1_scan_offsets.size() > 5 ||
          std::abs(
              platform_direct_joint1_scan_offsets.front()) > 1.0e-6 ||
          !std::all_of(
              platform_direct_joint1_scan_offsets.begin(),
              platform_direct_joint1_scan_offsets.end(),
              [](double offset)
              {
                  return std::isfinite(offset) &&
                      std::abs(offset) <= 0.80;
              }) ||
          !std::isfinite(platform_direct_joint1_max_velocity) ||
          platform_direct_joint1_max_velocity <= 0.0 ||
          platform_direct_joint1_max_velocity > 0.20 ||
          !std::isfinite(platform_direct_joint1_max_acceleration) ||
          platform_direct_joint1_max_acceleration <= 0.0 ||
          platform_direct_joint1_max_acceleration > 0.30 ||
          !std::isfinite(
              platform_direct_joint1_collision_sample_step) ||
          platform_direct_joint1_collision_sample_step < 0.01 ||
          platform_direct_joint1_collision_sample_step > 0.10 ||
          !std::isfinite(platform_direct_joint1_goal_tolerance) ||
          platform_direct_joint1_goal_tolerance < 0.005 ||
          platform_direct_joint1_goal_tolerance > 0.03 ||
          !std::isfinite(platform_scan_max_total_joint_motion) ||
          platform_scan_max_total_joint_motion <= 0.0 ||
          platform_scan_max_total_joint_motion > 5.0 ||
          !std::isfinite(platform_scan_joint6_target) ||
          platform_scan_joint6_target < 1.20 ||
          platform_scan_joint6_target > 1.90 ||
          !std::isfinite(platform_scan_joint6_target_tolerance) ||
          platform_scan_joint6_target_tolerance < 0.05 ||
          platform_scan_joint6_target_tolerance > 0.30 ||
          !std::isfinite(platform_place_side_approach_distance) ||
          platform_place_side_approach_distance < 0.03 ||
          platform_place_side_approach_distance > 0.15 ||
          platform_place_yaw_candidate_count < 8 ||
          platform_place_yaw_candidate_count > 48 ||
          platform_place_offset_fallback_scales.empty() ||
          platform_place_offset_fallback_scales.size() > 4 ||
          std::abs(platform_place_offset_fallback_scales.front() - 1.0) >
              1.0e-9 ||
          !std::is_sorted(
              platform_place_offset_fallback_scales.rbegin(),
              platform_place_offset_fallback_scales.rend()) ||
          std::any_of(
              platform_place_offset_fallback_scales.begin(),
              platform_place_offset_fallback_scales.end(),
              [](const double scale)
              {
                  return !std::isfinite(scale) ||
                      scale < 0.0 || scale > 1.0;
              }) ||
          !std::isfinite(platform_place_ik_timeout) ||
          platform_place_ik_timeout < 0.05 ||
          platform_place_ik_timeout > 1.0 ||
          !std::isfinite(platform_place_velocity_scaling_factor) ||
          platform_place_velocity_scaling_factor <= 0.0 ||
          platform_place_velocity_scaling_factor > 0.10 ||
          !std::isfinite(platform_place_acceleration_scaling_factor) ||
          platform_place_acceleration_scaling_factor <= 0.0 ||
          platform_place_acceleration_scaling_factor > 0.05 ||
          !std::isfinite(platform_support_approach_height) ||
          platform_support_approach_height < 0.01 ||
          platform_support_approach_height > 0.05 ||
          platform_support_descent_steps < 2 ||
          platform_support_descent_steps > 10 ||
          !std::isfinite(platform_physical_support_extra_descent) ||
          platform_physical_support_extra_descent < 0.0 ||
          platform_physical_support_extra_descent > 0.025 ||
          platform_physical_support_extra_descent_steps < 2 ||
          platform_physical_support_extra_descent_steps > 10 ||
          !std::isfinite(platform_physical_support_settle_seconds) ||
          platform_physical_support_settle_seconds < 0.5 ||
          platform_physical_support_settle_seconds > 3.0 ||
          !std::isfinite(platform_place_max_vertical_tilt) ||
          platform_place_max_vertical_tilt < 0.30 ||
          platform_place_max_vertical_tilt > 0.75 ||
          !std::isfinite(platform_release_fingertip_downward_angle) ||
          platform_release_fingertip_downward_angle < 0.03 ||
          platform_release_fingertip_downward_angle > 0.15 ||
          !std::isfinite(
              platform_release_minimum_fingertip_downward_angle) ||
          platform_release_minimum_fingertip_downward_angle < 0.03 ||
          platform_release_minimum_fingertip_downward_angle > 0.12 ||
          platform_release_fingertip_downward_angle <
              platform_release_minimum_fingertip_downward_angle + 0.01 ||
          !std::isfinite(platform_post_release_settle_seconds) ||
          platform_post_release_settle_seconds < 0.5 ||
          platform_post_release_settle_seconds > 3.0 ||
          !std::isfinite(platform_extract_velocity_scaling_factor) ||
          platform_extract_velocity_scaling_factor <= 0.0 ||
          platform_extract_velocity_scaling_factor > 0.15 ||
          !std::isfinite(platform_extract_acceleration_scaling_factor) ||
          platform_extract_acceleration_scaling_factor <= 0.0 ||
          platform_extract_acceleration_scaling_factor > 0.08 ||
          !std::isfinite(platform_release_extract_half_width) ||
          platform_release_extract_half_width <=
              handle_diameter / 2.0 + 0.001 ||
          platform_release_extract_half_width >=
              gripper_pregrasp_open ||
          2.0 * platform_release_extract_half_width +
              2.0 * finger_thickness +
              2.0 * minimum_gap_clearance >
              handle_outer_width - 2.0 * handle_diameter ||
          !std::isfinite(platform_edge_margin) ||
          platform_edge_margin < 0.005 ||
          platform_edge_margin > 0.10 ||
          !std::isfinite(platform_place_offset_x) ||
          !std::isfinite(platform_place_offset_y) ||
          !std::isfinite(perceived_platform_size_x) ||
          !std::isfinite(perceived_platform_size_y) ||
          !std::isfinite(perceived_platform_size_z) ||
          perceived_platform_size_x <= 0.0 ||
          perceived_platform_size_y <= 0.0 ||
          perceived_platform_size_z <= 0.0 ||
          std::abs(platform_place_offset_x) + bag_length / 2.0 +
              platform_edge_margin > perceived_platform_size_x / 2.0 ||
          std::abs(platform_place_offset_y) + bag_depth / 2.0 +
              platform_edge_margin > perceived_platform_size_y / 2.0 ||
          perceived_platform_size_x > 1.0 ||
          perceived_platform_size_y > 1.0 ||
          perceived_platform_size_z > 0.5)) ||
        (direct_carry_after_grasp && preset_carry_after_grasp) ||
        (dynamic_carry_target_selection &&
         !preset_carry_after_grasp) ||
        (preset_carry_after_grasp &&
         (!valid_joint_target(carry_pose_joints) ||
          !std::isfinite(
              preset_carry_max_orientation_deviation) ||
          preset_carry_max_orientation_deviation <= 0.0 ||
          preset_carry_max_orientation_deviation > 0.35 ||
          !std::isfinite(preset_carry_max_vertical_tilt) ||
          preset_carry_max_vertical_tilt <= 0.0 ||
          preset_carry_max_vertical_tilt > 0.35 ||
          (dynamic_carry_target_selection &&
           (!std::isfinite(dynamic_carry_orientation_tilt_range) ||
            dynamic_carry_orientation_tilt_range <= 0.0 ||
            dynamic_carry_orientation_tilt_range > 0.80 ||
            !std::isfinite(dynamic_carry_orientation_tilt_step) ||
            dynamic_carry_orientation_tilt_step <= 0.0 ||
            dynamic_carry_orientation_tilt_step >
                dynamic_carry_orientation_tilt_range ||
            !std::isfinite(dynamic_carry_joint6_target) ||
            dynamic_carry_joint6_target < 1.20 ||
            dynamic_carry_joint6_target > 1.90 ||
            !std::isfinite(dynamic_carry_joint6_target_tolerance) ||
            dynamic_carry_joint6_target_tolerance < 0.05 ||
            dynamic_carry_joint6_target_tolerance > 0.30 ||
            !std::isfinite(dynamic_carry_max_abs_tcp_y) ||
            dynamic_carry_max_abs_tcp_y < 0.005 ||
            dynamic_carry_max_abs_tcp_y > 0.10 ||
            !std::isfinite(dynamic_carry_ik_timeout) ||
            dynamic_carry_ik_timeout < 0.05 ||
            dynamic_carry_ik_timeout > 1.0 ||
            !std::isfinite(
                dynamic_carry_min_joint_limit_margin) ||
            dynamic_carry_min_joint_limit_margin < 0.05 ||
            dynamic_carry_min_joint_limit_margin > 0.30 ||
            !std::isfinite(
                dynamic_carry_max_total_joint_motion) ||
            dynamic_carry_max_total_joint_motion < 2.0 ||
            dynamic_carry_max_total_joint_motion > 10.0 ||
            !std::isfinite(dynamic_carry_max_joint6_delta) ||
            dynamic_carry_max_joint6_delta < 0.20 ||
            dynamic_carry_max_joint6_delta > 1.20 ||
            !std::isfinite(
                dynamic_carry_max_joint6_velocity) ||
            dynamic_carry_max_joint6_velocity <= 0.0 ||
            dynamic_carry_max_joint6_velocity > 0.20 ||
            !std::isfinite(
                dynamic_carry_max_joint6_acceleration) ||
            dynamic_carry_max_joint6_acceleration <= 0.0 ||
            dynamic_carry_max_joint6_acceleration > 1.0 ||
            !std::isfinite(dynamic_carry_max_tcp_radius) ||
            dynamic_carry_max_tcp_radius <= 0.15 ||
            dynamic_carry_max_tcp_radius > 0.40 ||
            !std::isfinite(dynamic_carry_min_tcp_z) ||
            !std::isfinite(dynamic_carry_max_tcp_z) ||
            dynamic_carry_min_tcp_z < workspace_min_z ||
            dynamic_carry_max_tcp_z > workspace_max_z ||
            dynamic_carry_min_tcp_z >= dynamic_carry_max_tcp_z ||
            !std::isfinite(dynamic_carry_settle_seconds) ||
            dynamic_carry_settle_seconds < 0.2 ||
            dynamic_carry_settle_seconds > 5.0)) ||
          max_carry_wrist_rotation <= 0.0 ||
          carry_velocity_scaling_factor <= 0.0 ||
          carry_velocity_scaling_factor > 1.0 ||
          carry_acceleration_scaling_factor <= 0.0 ||
          carry_acceleration_scaling_factor > 1.0)) ||
        (direct_carry_after_grasp &&
         (!std::isfinite(direct_carry_retract_distance) ||
          direct_carry_retract_distance <= 0.0 ||
          direct_carry_retract_distance > 0.40 ||
          !std::isfinite(direct_carry_target_tcp_z) ||
          direct_carry_target_tcp_z < workspace_min_z ||
          direct_carry_target_tcp_z > workspace_max_z ||
          !std::isfinite(
              direct_carry_cartesian_required_fraction) ||
          direct_carry_cartesian_required_fraction < 0.95 ||
          direct_carry_cartesian_required_fraction > 1.0 ||
          !std::isfinite(
              direct_carry_max_orientation_deviation) ||
          direct_carry_max_orientation_deviation <= 0.0 ||
          direct_carry_max_orientation_deviation > 0.10 ||
          !std::isfinite(direct_carry_max_vertical_tilt) ||
          direct_carry_max_vertical_tilt <= 0.0 ||
          direct_carry_max_vertical_tilt > 0.20 ||
          max_carry_wrist_rotation <= 0.0 ||
          carry_velocity_scaling_factor <= 0.0 ||
          carry_velocity_scaling_factor > 1.0 ||
          carry_acceleration_scaling_factor <= 0.0 ||
          carry_acceleration_scaling_factor > 1.0)) ||
        (gripper_force_backend != "gazebo_effort" &&
         gripper_force_backend != "piper_joint_command") ||
        real_gripper_hold_position < 0.0 ||
        real_gripper_hold_position > 0.04 ||
        (gripper_force_backend == "piper_joint_command" &&
         use_gazebo_grasp_lock) ||
        (use_preset_place_joints &&
         (
          !valid_joint_target(preset_place_high_joints) ||
          !valid_joint_target(preset_place_release_joints))))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Pregrasp offsets, bag, workspace, and mounted-scene geometry "
            "parameters are invalid. Pregrasp joint2/joint5 offsets must be "
            "finite, within +/-0.20 rad, and approximately opposite. "
            "The selected inner-finger path must retain the configured "
            "minimum aperture clearance after its gap bias. Supervised "
            "insertion steps must "
            "be in (0, 0.01] m with a 30-3600 s timeout. "
            "Gripper openings must satisfy 0 < pregrasp <= release <= "
            "0.04 m.");
        rclcpp::shutdown();
        return 1;
    }

    /*
     * 在 executor 开始 spin 前创建 client、publisher 和 timer，
     * 避免运行中动态修改 node 的可执行实体。
     */
    GripperForceManager force_manager(
        node,
        gripper_force_backend,
        real_gripper_hold_position);
    SupervisedMotionGate supervised_gate(
        node,
        supervised_insertion || supervised_close_confirmation,
        supervised_confirmation_timeout);
    const auto gazebo_grasp_lock_client =
        node->create_client<std_srvs::srv::SetBool>(
            "/takeaway_bag/set_attached");
    const auto compute_ik_client =
        node->create_client<moveit_msgs::srv::GetPositionIK>(
            "/compute_ik");
    PlatformPoseInbox platform_pose_inbox;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
        platform_pose_subscription;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr
        platform_perception_start_client;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr
        platform_perception_reset_client;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr
        platform_perception_stop_client;
    FollowJointTrajectoryClient::SharedPtr platform_direct_arm_client;
    rclcpp::Client<moveit_msgs::srv::GetStateValidity>::SharedPtr
        platform_state_validity_client;
    if (perception_guided_place_after_carry)
    {
        platform_pose_subscription = node->create_subscription<
            geometry_msgs::msg::PoseStamped>(
                platform_pose_topic,
                rclcpp::QoS(1).reliable().transient_local(),
                [&platform_pose_inbox](
                    const geometry_msgs::msg::PoseStamped& message)
                {
                    platform_pose_inbox.store(message);
                });
        platform_perception_start_client =
            node->create_client<std_srvs::srv::Trigger>(
                platform_perception_start_service);
        platform_perception_reset_client =
            node->create_client<std_srvs::srv::Trigger>(
                platform_perception_reset_service);
        platform_perception_stop_client =
            node->create_client<std_srvs::srv::Trigger>(
                platform_perception_stop_service);
        platform_direct_arm_client =
            rclcpp_action::create_client<FollowJointTrajectory>(
                node,
                "/arm_controller/follow_joint_trajectory");
        platform_state_validity_client =
            node->create_client<moveit_msgs::srv::GetStateValidity>(
                "/check_state_validity");
    }
    (void)platform_pose_subscription;
    const auto task_result_publisher =
        node->create_publisher<std_msgs::msg::String>(
            task_result_topic,
            rclcpp::QoS(1).reliable().transient_local());
    const auto carry_status_publisher =
        node->create_publisher<std_msgs::msg::String>(
            "~/carry_status",
            rclcpp::QoS(1).reliable().transient_local());
    const auto publish_carry_status =
        [&carry_status_publisher](
            const std::string& state,
            const std::string& detail,
            const CarryTrajectoryMetrics* metrics)
        {
            std::ostringstream stream;
            stream << "{\"interface_version\":\"piper_carry_status/v1\","
                   << "\"state\":\"" << state << "\","
                   << "\"detail\":\"" << detail << "\"";
            if (metrics)
            {
                stream << ",\"maximum_vertical_tilt\":"
                       << metrics->maximum_vertical_tilt
                       << ",\"endpoint_tcp_y\":"
                       << metrics->endpoint_tcp_y
                       << ",\"joint6_end\":"
                       << metrics->joint6_end
                       << ",\"joint6_target_error\":"
                       << metrics->joint6_target_error
                       << ",\"maximum_joint6_delta\":"
                       << metrics->maximum_joint6_delta
                       << ",\"maximum_joint6_velocity\":"
                       << metrics->maximum_joint6_velocity
                       << ",\"maximum_joint6_acceleration\":"
                       << metrics->maximum_joint6_acceleration
                       << ",\"total_joint_motion\":"
                       << metrics->total_joint_motion;
            }
            stream << "}";
            std_msgs::msg::String message;
            message.data = stream.str();
            carry_status_publisher->publish(message);
        };
    bool gazebo_grasp_locked = false;

    rclcpp::executors::SingleThreadedExecutor
        executor;

    executor.add_node(node);

    std::thread spin_thread(
        [&executor]()
        {
            executor.spin();
        });

    auto finish =
        [&](int return_code)
        {
            if (gazebo_grasp_locked)
            {
                if (!setGazeboGraspLock(
                        node,
                        gazebo_grasp_lock_client,
                        false))
                {
                    RCLCPP_ERROR(
                        node->get_logger(),
                        "Failed to remove Gazebo grasp lock during cleanup.");
                }
                gazebo_grasp_locked = false;
            }

            force_manager.stopEffort(return_code == 0);

            std_msgs::msg::String result_message;
            result_message.data =
                return_code == 0
                ? "{\"interface_version\":\"piper_pick_task_result/v1\","
                  "\"state\":\"SUCCEEDED\",\"return_code\":0}"
                : "{\"interface_version\":\"piper_pick_task_result/v1\","
                  "\"state\":\"FAILED\",\"return_code\":1}";
            task_result_publisher->publish(result_message);
            rclcpp::sleep_for(100ms);

            executor.cancel();

            if (spin_thread.joinable())
            {
                spin_thread.join();
            }

            rclcpp::shutdown();
            return return_code;
        };

    MoveGroupInterface arm(node, "arm");
    MoveGroupInterface gripper(node, "gripper");

    moveit::planning_interface::
        PlanningSceneInterface scene;

    arm.detachObject("takeaway_bag");
    scene.removeCollisionObjects(
        {
            "takeaway_bag",
            go2_body.id,
            mount.id,
            platform.id,
            drop_platform.id,
            "perceived_drop_platform"
        });

    if (add_mounted_scene_collision)
    {
        if (!applyMountedSceneCollisionGeometry(
                scene,
                go2_body,
                mount,
                platform,
                drop_platform,
                place_after_pick &&
                    !perception_guided_place_after_carry))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Failed to add mounted-scene collision "
                "geometry to the MoveIt planning scene.");
            return finish(1);
        }

        RCLCPP_INFO(
            node->get_logger(),
            "Mounted-scene collision geometry added in base_link: "
            "Go2 body, adapter, pickup platform%s.",
            place_after_pick && !perception_guided_place_after_carry
                ? ", and fixed side drop platform"
                : "");
    }

    std::this_thread::sleep_for(500ms);

    arm.setPoseReferenceFrame("base_link");
    arm.setEndEffectorLink("tcp_link");
    arm.setWorkspace(
        workspace_min_x,
        workspace_min_y,
        workspace_min_z,
        workspace_max_x,
        workspace_max_y,
        workspace_max_z);
    arm.setPlanningTime(10.0);
    arm.setNumPlanningAttempts(20);
    arm.setMaxVelocityScalingFactor(
        arm_velocity_scaling_factor);
    arm.setMaxAccelerationScalingFactor(
        arm_acceleration_scaling_factor);
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.10);

    if (enforce_physical_joint_constraints)
    {
        if (!std::isfinite(physical_joint_limit_inset) ||
            physical_joint_limit_inset < 0.0 ||
            physical_joint_limit_inset > 0.01)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "physical_joint_limit_inset must be in [0.0, 0.01] rad.");
            return finish(1);
        }
        arm.setPathConstraints(
            makePhysicalPiperJointConstraints(
                physical_joint_limit_inset));
        RCLCPP_INFO(
            node->get_logger(),
            "Physical PiPER joint constraints enabled inside the selected "
            "MoveIt planning envelope (boundary inset %.4f rad).",
            physical_joint_limit_inset);
    }

    gripper.setPlanningTime(5.0);

    if (alignment_only_grasp &&
        (supervised_insertion ||
         autonomous_cartesian_insertion_enabled ||
         use_adaptive_insertion_depth))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "alignment_only_grasp requires supervised, autonomous, and "
            "adaptive insertion features to be disabled.");
        return finish(1);
    }

    if (!supervised_insertion &&
        !autonomous_cartesian_insertion_enabled &&
        !alignment_only_grasp &&
        !direct_grasp_without_cartesian_alignment)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Automatic continuous Cartesian insertion is disabled by the "
            "active profile, but alignment-only grasp is not enabled. No "
            "pregrasp, close, or lift motion will be attempted.");
        return finish(1);
    }

    if (return_to_zero_before_pick)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "0. Returning arm to named target '%s' before pick",
            zero_named_target.c_str());

        if (!planAndExecuteNamedTarget(
                arm,
                zero_named_target))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Pre-pick homing failed; aborting this trial.");
            return finish(1);
        }

        std::this_thread::sleep_for(300ms);
    }

    if (move_to_named_pregrasp)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "1. Moving arm to named target '%s'",
            pregrasp_named_target.c_str());

        const std::map<std::string, double> pregrasp_joint_offsets{
            {"joint2", pregrasp_joint2_offset},
            {"joint5", pregrasp_joint5_offset}
        };

        if (!planAndExecuteNamedTarget(
                arm,
                pregrasp_named_target,
                pregrasp_joint_offsets))
        {
            return finish(1);
        }

        std::this_thread::sleep_for(200ms);
    }
    else
    {
        RCLCPP_INFO(
            node->get_logger(),
            "1. Skipping the fixed named pregrasp; planning the visual "
            "approach directly from the current arm state.");
    }

    const geometry_msgs::msg::Pose
        named_pregrasp_pose =
            arm.getCurrentPose(
                "tcp_link").pose;

    tf2::Quaternion pregrasp_quaternion;

    tf2::fromMsg(
        named_pregrasp_pose.orientation,
        pregrasp_quaternion);

    if (pregrasp_quaternion.length2() <
        1.0e-12)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Named pregrasp orientation is invalid.");
        return finish(1);
    }

    pregrasp_quaternion.normalize();

    const auto named_pregrasp_orientation =
        tf2::toMsg(pregrasp_quaternion);

    tf2::Quaternion horizontal_orientation;
    horizontal_orientation.setRPY(0.0, grasp_pitch, 0.0);
    tf2::Quaternion wrist_rotation;
    wrist_rotation.setRPY(0.0, 0.0, wrist_roll);
    tf2::Quaternion randomized_bag_rotation;
    randomized_bag_rotation.setRPY(
        0.0,
        0.0,
        bag_yaw - reference_bag_yaw);
    tf2::Quaternion grasp_quaternion =
        randomized_bag_rotation *
        horizontal_orientation *
        wrist_rotation;
    grasp_quaternion.normalize();
    const auto grasp_orientation =
        tf2::toMsg(grasp_quaternion);

    RCLCPP_INFO(
        node->get_logger(),
        "Initial TCP before visual approach: "
        "position=(%.3f, %.3f, %.3f), "
        "orientation=(%.4f, %.4f, %.4f, %.4f)",
        named_pregrasp_pose.position.x,
        named_pregrasp_pose.position.y,
        named_pregrasp_pose.position.z,
        named_pregrasp_orientation.x,
        named_pregrasp_orientation.y,
        named_pregrasp_orientation.z,
        named_pregrasp_orientation.w);

    RCLCPP_INFO(
        node->get_logger(),
        "Using horizontal handle-grasp pitch %.3f rad, "
        "joint6/TCP roll %.3f rad, and bag yaw delta %.3f rad "
        "(orientation=%.4f, %.4f, %.4f, %.4f)",
        grasp_pitch,
        wrist_roll,
        bag_yaw - reference_bag_yaw,
        grasp_orientation.x,
        grasp_orientation.y,
        grasp_orientation.z,
        grasp_orientation.w);

    RCLCPP_INFO(
        node->get_logger(),
        "2. Opening gripper to pregrasp half-width %.3f m",
        gripper_pregrasp_open);

    if (!setGripperPosition(
            gripper,
            gripper_pregrasp_open,
            gripper_open_velocity_scale,
            gripper_acceleration_scale))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to open gripper.");
        return finish(1);
    }

    geometry_msgs::msg::Pose handle_apex_pose;
    handle_apex_pose.position.x =
        bag_x + grasp_offset_x;
    handle_apex_pose.position.y =
        bag_y + grasp_offset_y;
    handle_apex_pose.position.z =
        bag_ground_z + bag_height +
        handle_diameter / 2.0 -
        handle_mount_overlap +
        handle_outer_width / 2.0 +
        grasp_offset_z;
    handle_apex_pose.orientation =
        grasp_orientation;

    const tf2::Vector3 probe_direction =
        tf2::quatRotate(
            grasp_quaternion,
            tf2::Vector3(0.0, 0.0, 1.0));

    const tf2::Vector3 opening_direction =
        tf2::quatRotate(
            grasp_quaternion,
            tf2::Vector3(0.0, 1.0, 0.0));

    geometry_msgs::msg::Pose grasp_alignment_pose =
        handle_apex_pose;
    if (grasp_target_semantics == "inner_finger_gap_center")
    {
        const double aperture_height =
            handle_outer_width / 2.0 - handle_mount_overlap;
        const double gap_center_z =
            bag_ground_z + bag_height + aperture_height / 2.0 +
            grasp_offset_z;
        const double tcp_to_inner_finger_center =
            gripper_pregrasp_open + finger_thickness / 2.0 +
            inner_finger_gap_bias;
        grasp_alignment_pose.position.x =
            bag_x + grasp_offset_x +
            opening_direction.x() * tcp_to_inner_finger_center;
        grasp_alignment_pose.position.y =
            bag_y + grasp_offset_y +
            opening_direction.y() * tcp_to_inner_finger_center;
        grasp_alignment_pose.position.z =
            gap_center_z +
            opening_direction.z() * tcp_to_inner_finger_center;

        RCLCPP_INFO(
            node->get_logger(),
            "Inner-finger aperture model: gap height=%.4f m, finger "
            "thickness=%.4f m, two-sided residual clearance=%.4f m, "
            "gap bias=%+.4f m, negative/positive-side clearances="
            "%.4f/%.4f m, TCP-to-inner-finger-centre=%.4f m.",
            aperture_height,
            finger_thickness,
            aperture_height - finger_thickness,
            inner_finger_gap_bias,
            (aperture_height - finger_thickness) / 2.0 +
                inner_finger_gap_bias,
            (aperture_height - finger_thickness) / 2.0 -
                inner_finger_gap_bias,
            tcp_to_inner_finger_center);
    }
    else if (grasp_target_semantics == "aruco_relative_tcp")
    {
        tf2::Quaternion base_to_handle;
        tf2::fromMsg(
            perceived_handle_orientation.value(),
            base_to_handle);
        base_to_handle.normalize();

        tf2::Quaternion marker_to_handle(
            aruco_marker_to_handle_quaternion[0],
            aruco_marker_to_handle_quaternion[1],
            aruco_marker_to_handle_quaternion[2],
            aruco_marker_to_handle_quaternion[3]);
        marker_to_handle.normalize();
        tf2::Quaternion base_to_marker =
            base_to_handle * marker_to_handle.inverse();
        base_to_marker.normalize();

        const tf2::Vector3 marker_offset(
            aruco_tcp_offset_from_handle_xyz[0],
            aruco_tcp_offset_from_handle_xyz[1],
            aruco_tcp_offset_from_handle_xyz[2]);
        const tf2::Vector3 base_offset =
            tf2::quatRotate(base_to_marker, marker_offset);
        grasp_alignment_pose.position.x += base_offset.x();
        grasp_alignment_pose.position.y += base_offset.y();
        grasp_alignment_pose.position.z += base_offset.z();

        RCLCPP_INFO(
            node->get_logger(),
            "ArUco-relative TCP correction from the measured handle "
            "apex: marker-frame delta=(%+.4f, %+.4f, %+.4f) m, "
            "base_link delta=(%+.4f, %+.4f, %+.4f) m.",
            marker_offset.x(),
            marker_offset.y(),
            marker_offset.z(),
            base_offset.x(),
            base_offset.y(),
            base_offset.z());
    }

    geometry_msgs::msg::Pose grasp_pose =
        grasp_alignment_pose;
    grasp_pose.position.x +=
        probe_direction.x() * grasp_insertion_depth;
    grasp_pose.position.y +=
        probe_direction.y() * grasp_insertion_depth;
    grasp_pose.position.z +=
        probe_direction.z() * grasp_insertion_depth;

    if (direct_grasp_without_cartesian_alignment)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Takeaway bag origin=(%.3f, %.3f, %.3f), "
            "measured handle apex=(%.3f, %.3f, %.3f), "
            "direct TCP close target=(%.3f, %.3f, %.3f).",
            bag_x,
            bag_y,
            bag_ground_z,
            handle_apex_pose.position.x,
            handle_apex_pose.position.y,
            handle_apex_pose.position.z,
            grasp_pose.position.x,
            grasp_pose.position.y,
            grasp_pose.position.z);
    }
    else if (alignment_only_grasp)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Takeaway bag origin=(%.3f, %.3f, %.3f), "
            "measured handle apex=(%.3f, %.3f, %.3f), "
            "TCP alignment/close target=(%.3f, %.3f, %.3f); no inserted "
            "TCP target exists in alignment-only mode.",
            bag_x,
            bag_y,
            bag_ground_z,
            handle_apex_pose.position.x,
            handle_apex_pose.position.y,
            handle_apex_pose.position.z,
            grasp_alignment_pose.position.x,
            grasp_alignment_pose.position.y,
            grasp_alignment_pose.position.z);
    }
    else
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Takeaway bag origin=(%.3f, %.3f, %.3f), "
            "measured handle apex=(%.3f, %.3f, %.3f), "
            "TCP alignment target=(%.3f, %.3f, %.3f), "
            "inserted TCP target=(%.3f, %.3f, %.3f)",
            bag_x,
            bag_y,
            bag_ground_z,
            handle_apex_pose.position.x,
            handle_apex_pose.position.y,
            handle_apex_pose.position.z,
            grasp_alignment_pose.position.x,
            grasp_alignment_pose.position.y,
            grasp_alignment_pose.position.z,
            grasp_pose.position.x,
            grasp_pose.position.y,
            grasp_pose.position.z);
    }

    geometry_msgs::msg::Pose target_pregrasp_pose = grasp_pose;
    if (!direct_grasp_without_cartesian_alignment)
    {
        target_pregrasp_pose = grasp_alignment_pose;
        target_pregrasp_pose.position.x -=
            probe_direction.x() * approach_distance;
        target_pregrasp_pose.position.y -=
            probe_direction.y() * approach_distance;
        target_pregrasp_pose.position.z -=
            probe_direction.z() * approach_distance;
    }

    geometry_msgs::msg::Pose lift_pose =
        grasp_pose;

    tf2::Quaternion lift_horizontal_orientation;
    lift_horizontal_orientation.setRPY(
        0.0,
        grasp_pitch + lift_pitch_offset,
        0.0);
    tf2::Quaternion lift_quaternion =
        randomized_bag_rotation *
        lift_horizontal_orientation *
        wrist_rotation;
    lift_quaternion.normalize();
    lift_pose.orientation = tf2::toMsg(lift_quaternion);

    const double direct_lift_target_bag_ground_z =
        place_after_pick
        ? std::max(
            {lift_target_bag_ground_z,
             transport_min_bag_ground_z,
             bag_ground_z})
        : std::max(
            lift_target_bag_ground_z,
            bag_ground_z);
    const double direct_lift_distance =
        direct_lift_target_bag_ground_z - bag_ground_z;
    lift_pose.position.z += direct_lift_distance;

    double requested_lift_tcp_radius = std::hypot(
        lift_pose.position.x,
        lift_pose.position.y);
    bool use_retracting_lift =
        requested_lift_tcp_radius > lift_max_tcp_radius + 1.0e-6 &&
        direct_lift_distance > lift_clearance_before_retract + 1.0e-6;
    if (use_retracting_lift)
    {
        const double radial_scale =
            lift_max_tcp_radius / requested_lift_tcp_radius;
        lift_pose.position.x *= radial_scale;
        lift_pose.position.y *= radial_scale;
    }

    double grasp_tcp_offset_x =
        grasp_pose.position.x - bag_x;
    double grasp_tcp_offset_y =
        grasp_pose.position.y - bag_y;
    double grasp_tcp_offset_z =
        grasp_pose.position.z - bag_ground_z;

    tf2::Vector3 grasp_tcp_offset(
        grasp_tcp_offset_x,
        grasp_tcp_offset_y,
        grasp_tcp_offset_z);
    tf2::Vector3 place_tcp_offset =
        grasp_tcp_offset;

    geometry_msgs::msg::Pose place_pose;
    place_pose.position.x =
        place_x + place_tcp_offset.x();
    place_pose.position.y =
        place_y + place_tcp_offset.y();
    place_pose.position.z =
        place_ground_z + place_release_clearance +
        place_tcp_offset.z();
    place_pose.orientation =
        grasp_orientation;

    geometry_msgs::msg::Pose side_transfer_pose =
        place_pose;
    side_transfer_pose.position.z =
        lift_pose.position.z;

    const auto rebaseDownstreamPoses = [&]()
    {
        lift_pose = grasp_pose;
        lift_pose.orientation = tf2::toMsg(lift_quaternion);
        lift_pose.position.z += direct_lift_distance;
        requested_lift_tcp_radius = std::hypot(
            lift_pose.position.x,
            lift_pose.position.y);
        use_retracting_lift =
            requested_lift_tcp_radius >
                lift_max_tcp_radius + 1.0e-6 &&
            direct_lift_distance >
                lift_clearance_before_retract + 1.0e-6;
        if (use_retracting_lift)
        {
            const double radial_scale =
                lift_max_tcp_radius / requested_lift_tcp_radius;
            lift_pose.position.x *= radial_scale;
            lift_pose.position.y *= radial_scale;
        }

        grasp_tcp_offset_x = grasp_pose.position.x - bag_x;
        grasp_tcp_offset_y = grasp_pose.position.y - bag_y;
        grasp_tcp_offset_z = grasp_pose.position.z - bag_ground_z;
        grasp_tcp_offset = tf2::Vector3(
            grasp_tcp_offset_x,
            grasp_tcp_offset_y,
            grasp_tcp_offset_z);
        place_tcp_offset = grasp_tcp_offset;
        place_pose.position.x = place_x + place_tcp_offset.x();
        place_pose.position.y = place_y + place_tcp_offset.y();
        place_pose.position.z =
            place_ground_z + place_release_clearance +
            place_tcp_offset.z();
        place_pose.orientation = grasp_orientation;
        side_transfer_pose = place_pose;
        side_transfer_pose.position.z = lift_pose.position.z;
    };

    const std::vector<std::string> arm_joint_names{
        "joint1",
        "joint2",
        "joint3",
        "joint4",
        "joint5",
        "joint6"
    };
    std::map<std::string, double> preset_high_target;
    std::map<std::string, double> carry_high_target;
    std::map<std::string, double> preset_release_target;
    std::map<std::string, double> preset_carry_target;
    if (preset_carry_after_grasp)
    {
        for (std::size_t index = 0;
             index < arm_joint_names.size();
             ++index)
        {
            preset_carry_target[arm_joint_names[index]] =
                carry_pose_joints[index];
        }
    }
    if (use_preset_place_joints)
    {
        for (std::size_t index = 0;
             index < arm_joint_names.size();
             ++index)
        {
            preset_high_target[arm_joint_names[index]] =
                preset_place_high_joints[index];
            preset_release_target[arm_joint_names[index]] =
                preset_place_release_joints[index];
        }

        carry_high_target = preset_high_target;
        carry_high_target["joint5"] -=
            post_lift_joint5_raise_angle;
    }

    if (direct_grasp_without_cartesian_alignment)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "3. Planning directly to the final TCP close target "
            "(%.3f, %.3f, %.3f); no 20 mm Cartesian alignment "
            "or insertion stage exists.",
            target_pregrasp_pose.position.x,
            target_pregrasp_pose.position.y,
            target_pregrasp_pose.position.z);
    }
    else
    {
        RCLCPP_INFO(
            node->get_logger(),
            "3. Planning to horizontal rear approach pose "
            "(%.3f, %.3f, %.3f)",
            target_pregrasp_pose.position.x,
            target_pregrasp_pose.position.y,
            target_pregrasp_pose.position.z);
    }

    if (!planAndExecutePose(
            arm,
            node,
            compute_ik_client,
            target_pregrasp_pose,
            "tcp_link"))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            direct_grasp_without_cartesian_alignment
                ? "Failed to reach the direct TCP close target."
                : "Failed to reach approach pose.");
        return finish(1);
    }

    if (direct_grasp_without_cartesian_alignment)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "4. Direct close target reached. Cartesian alignment, "
            "insertion, and matching Cartesian retraction are disabled.");
    }
    else if (alignment_only_grasp)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "4. Alignment-only grasp: moving %.3f m from the true rear "
            "approach point to the alignment plane; insertion depth is "
            "exactly 0.000 m.",
            approach_distance);
    }
    else
    {
        RCLCPP_INFO(
            node->get_logger(),
            "4. Probing from a true rear approach point: %.3f m to the "
            "alignment plane plus %.3f m insertion",
            approach_distance,
            grasp_insertion_depth);
    }

    const auto recoverFromInsertion = [&]()
    {
        arm.stop();
        if (direct_grasp_without_cartesian_alignment)
        {
            RCLCPP_WARN(
                node->get_logger(),
                "Pre-close validation did not continue; returning "
                "directly to '%s' without a Cartesian retraction stage.",
                zero_named_target.c_str());
            return planAndExecuteNamedTarget(arm, zero_named_target);
        }

        RCLCPP_WARN(
            node->get_logger(),
            "Insertion did not continue; retracting along the "
            "validated approach path before returning to '%s'.",
            zero_named_target.c_str());
        const bool retracted = moveCartesian(
            arm,
            target_pregrasp_pose,
            0.95,
            arm_velocity_scaling_factor,
            arm_acceleration_scaling_factor);
        if (!retracted)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Automatic supervised retraction failed. The trajectory "
                "bridge may already be locked; do not approach the arm.");
            return false;
        }
        if (!planAndExecuteNamedTarget(arm, zero_named_target))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Retraction succeeded but the return to '%s' failed.",
                zero_named_target.c_str());
            return false;
        }
        return true;
    };

    bool insertion_completed = false;
    if (direct_grasp_without_cartesian_alignment)
    {
        grasp_insertion_depth = 0.0;
        grasp_pose = grasp_alignment_pose;
        rebaseDownstreamPoses();
        insertion_completed = true;
    }
    else if (supervised_insertion)
    {
        const double insertion_travel =
            approach_distance + grasp_insertion_depth;
        const int insertion_segments = std::max(
            1,
            static_cast<int>(std::ceil(
                insertion_travel / supervised_insertion_step)));
        insertion_completed = true;
        for (int segment = 1;
             segment <= insertion_segments;
             ++segment)
        {
            const double fraction =
                static_cast<double>(segment) /
                static_cast<double>(insertion_segments);
            const double travel = insertion_travel * fraction;
            const std::string stage =
                "insertion_segment_" + std::to_string(segment) +
                "_of_" + std::to_string(insertion_segments) +
                "_travel_m_" + std::to_string(travel);
            const auto decision = supervised_gate.waitForDecision(
                stage,
                true);
            if (decision == SupervisedDecision::Abort)
            {
                insertion_completed = false;
                break;
            }
            if (decision == SupervisedDecision::FinishInsertion)
            {
                const double completed_travel = insertion_travel *
                    static_cast<double>(segment - 1) /
                    static_cast<double>(insertion_segments);
                RCLCPP_WARN(
                    node->get_logger(),
                    "Operator ended insertion early at %.4f m of %.4f m; "
                    "holding the current TCP pose before the separate "
                    "gripper-close confirmation.",
                    completed_travel,
                    insertion_travel);

                // All downstream poses must start from the actual early-stop
                // pose. Otherwise the lift Cartesian goal would silently
                // include the skipped forward insertion distance.
                grasp_pose = arm.getCurrentPose("tcp_link").pose;
                rebaseDownstreamPoses();

                RCLCPP_WARN(
                    node->get_logger(),
                    "Early-stop downstream poses rebased to actual TCP "
                    "(%.4f, %.4f, %.4f); the next lift changes Z by "
                    "%.4f m without completing skipped insertion.",
                    grasp_pose.position.x,
                    grasp_pose.position.y,
                    grasp_pose.position.z,
                    direct_lift_distance);
                break;
            }
            if (!moveCartesian(
                    arm,
                    interpolatePose(
                        target_pregrasp_pose,
                        grasp_pose,
                        fraction),
                    0.95,
                    arm_velocity_scaling_factor,
                    arm_acceleration_scaling_factor))
            {
                insertion_completed = false;
                break;
            }
            std::this_thread::sleep_for(250ms);
        }
    }
    else
    {
        if (alignment_only_grasp)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Executing the only forward Cartesian path: strict "
                "alignment with zero insertion.");
        }
        else
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Executing strict Cartesian alignment before one-shot "
                "insertion fallback planning.");
        }
        const bool alignment_completed = moveCartesian(
            arm,
            grasp_alignment_pose,
            cartesian_insertion_required_fraction,
            arm_velocity_scaling_factor,
            arm_acceleration_scaling_factor);
        if (alignment_completed && alignment_only_grasp)
        {
            grasp_insertion_depth = 0.0;
            grasp_pose = grasp_alignment_pose;
            rebaseDownstreamPoses();
            insertion_completed = true;
            RCLCPP_INFO(
                node->get_logger(),
                "Alignment-only target reached. No insertion target or "
                "insertion path was generated, planned, or executed; "
                "closing the gripper at the alignment plane.");
        }
        else if (alignment_completed)
        {
            const auto depth_candidates = insertionDepthCandidates(
                grasp_insertion_depth,
                minimum_grasp_insertion_depth,
                insertion_fallback_step);
            for (std::size_t attempt = 0;
                 attempt < depth_candidates.size();
                 ++attempt)
            {
                const double candidate_depth = depth_candidates[attempt];
                geometry_msgs::msg::Pose candidate_pose =
                    grasp_alignment_pose;
                candidate_pose.position.x +=
                    probe_direction.x() * candidate_depth;
                candidate_pose.position.y +=
                    probe_direction.y() * candidate_depth;
                candidate_pose.position.z +=
                    probe_direction.z() * candidate_depth;

                RCLCPP_INFO(
                    node->get_logger(),
                    "Cartesian insertion candidate %zu/%zu: %.3f m; "
                    "only a complete path is executable.",
                    attempt + 1,
                    depth_candidates.size(),
                    candidate_depth);
                if (!moveCartesian(
                        arm,
                        candidate_pose,
                        cartesian_insertion_required_fraction,
                        arm_velocity_scaling_factor,
                        arm_acceleration_scaling_factor))
                {
                    continue;
                }

                grasp_insertion_depth = candidate_depth;
                grasp_pose = candidate_pose;
                rebaseDownstreamPoses();
                insertion_completed = true;
                RCLCPP_INFO(
                    node->get_logger(),
                    "Accepted complete Cartesian insertion at %.3f m; "
                    "downstream lift and return poses were rebased.",
                    grasp_insertion_depth);
                break;
            }
        }
    }

    if (!insertion_completed)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Cartesian insertion was aborted or failed.");
        recoverFromInsertion();
        return finish(1);
    }

    moveit_msgs::msg::RobotTrajectory direct_carry_plan;
    MoveGroupInterface::Plan preset_carry_plan;
    std::map<std::string, double> selected_carry_target;
    CarryTrajectoryMetrics selected_carry_metrics;
    std::map<std::string, double> grasp_joint_target;
    if (preset_carry_after_grasp)
    {
        const std::vector<double> grasp_joint_values =
            arm.getCurrentJointValues();
        if (grasp_joint_values.size() != arm_joint_names.size())
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Cannot capture all six grasp-state joints before "
                "preplanning the preset carry motion.");
            recoverFromInsertion();
            return finish(1);
        }
        for (std::size_t index = 0;
             index < arm_joint_names.size();
             ++index)
        {
            grasp_joint_target[arm_joint_names[index]] =
                grasp_joint_values[index];
        }

        RCLCPP_INFO(
            node->get_logger(),
            dynamic_carry_target_selection
                ? "Preplanning dynamic +pi/2-wrist mobile carry "
                  "candidates before closure around the taught compact "
                  "XOZ-plane TCP region. Gripper verticality is relaxed, "
                  "but every complete path must satisfy the remaining "
                  "stability limits."
                : "Preplanning the collision-checked taught carry target "
                  "before closure. Execution is forbidden unless the "
                  "complete trajectory keeps the gripper within the "
                  "configured stability envelope.");
        arm.setMaxVelocityScalingFactor(
            carry_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            carry_acceleration_scaling_factor);
        bool carry_planned = false;
        if (dynamic_carry_target_selection)
        {
            carry_planned = planDynamicPlanarCarry(
                arm,
                node,
                compute_ik_client,
                grasp_pose,
                bag_ground_z,
                transport_min_bag_ground_z,
                arm_joint_names,
                carry_pose_joints,
                preset_carry_target,
                dynamic_carry_orientation_tilt_range,
                dynamic_carry_orientation_tilt_step,
                dynamic_carry_joint6_target,
                dynamic_carry_joint6_target_tolerance,
                dynamic_carry_max_abs_tcp_y,
                dynamic_carry_ik_timeout,
                dynamic_carry_min_joint_limit_margin,
                dynamic_carry_max_total_joint_motion,
                dynamic_carry_max_joint6_delta,
                dynamic_carry_max_joint6_velocity,
                dynamic_carry_max_joint6_acceleration,
                dynamic_carry_max_tcp_radius,
                dynamic_carry_min_tcp_z,
                dynamic_carry_max_tcp_z,
                preset_carry_plan,
                selected_carry_target,
                selected_carry_metrics);
        }
        else
        {
            carry_planned = planJointTarget(
                arm,
                preset_carry_target,
                preset_carry_plan,
                max_carry_wrist_rotation);
            selected_carry_target = preset_carry_target;
        }
        carry_planned = carry_planned &&
            trajectoryJoint6WithinLimit(
                preset_carry_plan.trajectory_,
                dynamic_carry_target_selection
                    ? dynamic_carry_max_joint6_delta
                    : max_carry_wrist_rotation);
        if (carry_planned && !dynamic_carry_target_selection)
        {
            carry_planned = trajectoryPreservesVerticalGripper(
                arm,
                preset_carry_plan.trajectory_,
                grasp_pose.orientation,
                preset_carry_max_orientation_deviation,
                preset_carry_max_vertical_tilt,
                preset_carry_allow_vertical_axis_rotation);
        }
        arm.setMaxVelocityScalingFactor(
            arm_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            arm_acceleration_scaling_factor);
        if (dynamic_carry_target_selection)
        {
            publish_carry_status(
                carry_planned ? "PLANNED" : "REJECTED_BEFORE_CLOSE",
                carry_planned
                    ? "complete_dynamic_carry_prevalidated"
                    : "no_candidate_satisfied_stability_envelope",
                carry_planned ? &selected_carry_metrics : nullptr);
        }
        if (!carry_planned)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                dynamic_carry_target_selection
                    ? "The complete dynamic mobile carry trajectory could "
                      "not be validated before gripper closure."
                    : "The complete taught-preset carry trajectory could "
                      "not be validated before gripper closure.");
            recoverFromInsertion();
            return finish(1);
        }
    }
    else if (direct_carry_after_grasp)
    {
        tf2::Quaternion captured_grasp_orientation;
        tf2::fromMsg(
            grasp_pose.orientation,
            captured_grasp_orientation);
        if (captured_grasp_orientation.length2() < 1.0e-12)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Cannot preplan vertical carry from an invalid captured "
                "grasp orientation.");
            recoverFromInsertion();
            return finish(1);
        }
        captured_grasp_orientation.normalize();

        const tf2::Vector3 captured_probe_direction =
            tf2::quatRotate(
                captured_grasp_orientation,
                tf2::Vector3(0.0, 0.0, 1.0));
        const tf2::Vector3 captured_opening_direction =
            tf2::quatRotate(
                captured_grasp_orientation,
                tf2::Vector3(0.0, 1.0, 0.0));
        const double horizontal_probe_norm = std::hypot(
            captured_probe_direction.x(),
            captured_probe_direction.y());
        if (horizontal_probe_norm < 1.0e-6 ||
            captured_opening_direction.z() <
                std::cos(direct_carry_max_vertical_tilt))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Captured grasp is not a valid vertical carry start: "
                "horizontal probe norm=%.5f, local-Y/base-Z "
                "alignment=%.5f (minimum=%.5f).",
                horizontal_probe_norm,
                captured_opening_direction.z(),
                std::cos(direct_carry_max_vertical_tilt));
            recoverFromInsertion();
            return finish(1);
        }

        geometry_msgs::msg::Pose direct_carry_pose = grasp_pose;
        direct_carry_pose.position.x -=
            direct_carry_retract_distance *
            captured_probe_direction.x() /
            horizontal_probe_norm;
        direct_carry_pose.position.y -=
            direct_carry_retract_distance *
            captured_probe_direction.y() /
            horizontal_probe_norm;
        direct_carry_pose.position.z = std::max(
            grasp_pose.position.z,
            direct_carry_target_tcp_z);

        if (direct_carry_pose.position.x < workspace_min_x ||
            direct_carry_pose.position.x > workspace_max_x ||
            direct_carry_pose.position.y < workspace_min_y ||
            direct_carry_pose.position.y > workspace_max_y ||
            direct_carry_pose.position.z < workspace_min_z ||
            direct_carry_pose.position.z > workspace_max_z)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Dynamic vertical carry target (%.3f, %.3f, %.3f) is "
                "outside the configured workspace.",
                direct_carry_pose.position.x,
                direct_carry_pose.position.y,
                direct_carry_pose.position.z);
            recoverFromInsertion();
            return finish(1);
        }

        RCLCPP_INFO(
            node->get_logger(),
            "Preplanning one collision-checked vertical-gripper carry "
            "departure before closure: TCP (%.3f, %.3f, %.3f) -> "
            "(%.3f, %.3f, %.3f), horizontal retract=%.3f m. The "
            "captured grasp quaternion is fixed for the complete path; "
            "no separate slow lift stage will be generated.",
            grasp_pose.position.x,
            grasp_pose.position.y,
            grasp_pose.position.z,
            direct_carry_pose.position.x,
            direct_carry_pose.position.y,
            direct_carry_pose.position.z,
            direct_carry_retract_distance);
        const bool carry_planned = planCartesian(
            arm,
            direct_carry_pose,
            direct_carry_plan,
            direct_carry_cartesian_required_fraction,
            carry_velocity_scaling_factor,
            carry_acceleration_scaling_factor) &&
            trajectoryJoint6WithinLimit(
                direct_carry_plan,
                max_carry_wrist_rotation) &&
            trajectoryPreservesVerticalGripper(
                arm,
                direct_carry_plan,
                grasp_pose.orientation,
                direct_carry_max_orientation_deviation,
                direct_carry_max_vertical_tilt);
        if (!carry_planned)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Complete vertical-gripper carry trajectory could not be "
                "validated before gripper closure.");
            recoverFromInsertion();
            return finish(1);
        }
    }

    if (supervised_gate.waitForDecision(
            "close_gripper_after_handle_is_visually_between_fingers") !=
        SupervisedDecision::Continue)
    {
        recoverFromInsertion();
        return finish(1);
    }

    RCLCPP_INFO(
        node->get_logger(),
        "5. Switching gripper to effort control");

    gripper.stop();

    if (!force_manager.switchToEffortControl())
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to switch to effort control.");
        return finish(1);
    }

    RCLCPP_INFO(
        node->get_logger(),
        "6. Applying %.2f N per finger",
        gripper_force);

    force_manager.startGrasp(gripper_force);

    std::this_thread::sleep_for(
        std::chrono::duration<double>(
            contact_wait_seconds));

    if (place_after_pick && use_gazebo_grasp_lock)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "6.5. Locking the closed physical grasp before lift");
        if (!setGazeboGraspLock(
                node,
                gazebo_grasp_lock_client,
                true))
        {
            force_manager.stopEffort();
            force_manager.switchToPositionControl();
            return finish(1);
        }
        gazebo_grasp_locked = true;
        std::this_thread::sleep_for(200ms);
    }

    bool moveit_object_attached = false;

    if (attach_moveit_object)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "7. Attaching virtual takeaway bag in MoveIt");

        const geometry_msgs::msg::Pose measured_grasp_tcp_pose =
            arm.getCurrentPose("tcp_link").pose;

        moveit_object_attached = attachTakeawayBagToMoveIt(
                scene,
                measured_grasp_tcp_pose,
                bag_x,
                bag_y,
                bag_ground_z,
                bag_yaw,
                bag_length,
                bag_depth,
                bag_height,
                handle_outer_width,
                handle_diameter,
                handle_mount_overlap);

        if (!moveit_object_attached)
        {
            RCLCPP_WARN(
                node->get_logger(),
                "MoveIt attach failed.");
            if (perception_guided_place_after_carry)
            {
                publish_carry_status(
                    "FAILED_HOLDING",
                    "platform_delivery_requires_attached_bag_collision_model",
                    nullptr);
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Perception-guided platform delivery is forbidden "
                    "without the attached bag collision model. The real "
                    "gripper hold remains latched.");
                return finish(1);
            }
        }

        std::this_thread::sleep_for(300ms);
    }
    else
    {
        RCLCPP_WARN(
            node->get_logger(),
            "7. MoveIt virtual attachment disabled "
            "for physical-grasp diagnosis.");
    }

    bool preset_carry_completed = false;
    bool direct_carry_completed = false;
    bool lift_completed = false;
    if (preset_carry_after_grasp)
    {
        RCLCPP_INFO(
            node->get_logger(),
            dynamic_carry_target_selection
                ? "8. Executing the prevalidated dynamic +pi/2-wrist "
                  "XOZ-plane carry trajectory while keeping the latched "
                  "gripper hold active."
                : "8. Executing the prevalidated joint trajectory to the "
                  "taught takeaway_bag_carry preset while keeping the "
                  "latched gripper hold active.");
        arm.setMaxVelocityScalingFactor(
            carry_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            carry_acceleration_scaling_factor);
        preset_carry_completed =
            arm.execute(preset_carry_plan) ==
            moveit::core::MoveItErrorCode::SUCCESS;
        arm.stop();
        arm.setMaxVelocityScalingFactor(
            arm_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            arm_acceleration_scaling_factor);
        lift_completed = preset_carry_completed;
        if (preset_carry_completed &&
            dynamic_carry_target_selection)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Dynamic carry reached. Holding the compact arm posture "
                "stationary for %.2f s before a separate mobile-base "
                "safety controller may consider walking.",
                dynamic_carry_settle_seconds);
            std::this_thread::sleep_for(
                std::chrono::duration<double>(
                    dynamic_carry_settle_seconds));
            publish_carry_status(
                perception_guided_place_after_carry
                    ? "CARRY_REACHED_FOR_DELIVERY"
                    : "ARM_CARRY_READY",
                perception_guided_place_after_carry
                    ? "platform_scan_pending_base_must_remain_stationary"
                    : "requires_independent_mobile_base_safety_interlock",
                &selected_carry_metrics);
        }
    }
    else if (direct_carry_after_grasp)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "8. Executing the prevalidated constant-orientation departure "
            "to the dynamic vertical-gripper carry pose; the separate "
            "slow lift stage is disabled.");
        arm.setMaxVelocityScalingFactor(
            carry_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            carry_acceleration_scaling_factor);
        direct_carry_completed =
            arm.execute(direct_carry_plan) ==
            moveit::core::MoveItErrorCode::SUCCESS;
        arm.stop();
        arm.setMaxVelocityScalingFactor(
            arm_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            arm_acceleration_scaling_factor);
        lift_completed = direct_carry_completed;
    }
    else
    {
        RCLCPP_INFO(
            node->get_logger(),
            "8. Dynamically lifting %.3f m "
            "to fixed bag-bottom base_link Z=%.3f at velocity scale=%.3f, "
            "acceleration scale=%.3f, pitch %.3f -> %.3f rad, mode=%s",
            direct_lift_distance,
            direct_lift_target_bag_ground_z,
            lift_velocity_scaling_factor,
            lift_acceleration_scaling_factor,
            grasp_pitch,
            grasp_pitch + lift_pitch_offset,
            use_retracting_lift ? "clear_then_retract" : "vertical");

        lift_completed = direct_lift_distance <= 1.0e-6;
        if (!lift_completed && use_retracting_lift)
        {
            geometry_msgs::msg::Pose clearance_pose = grasp_pose;
            clearance_pose.orientation = lift_pose.orientation;
            clearance_pose.position.z +=
                lift_clearance_before_retract;

            RCLCPP_INFO(
                node->get_logger(),
                "Far-reach lift: clearing the pickup surface by %.3f m "
                "before retracting TCP radius %.3f -> %.3f m in %d "
                "segments.",
                lift_clearance_before_retract,
                requested_lift_tcp_radius,
                lift_max_tcp_radius,
                lift_retract_segments);

            lift_completed = moveCartesian(
                arm,
                clearance_pose,
                0.95,
                lift_velocity_scaling_factor,
                lift_acceleration_scaling_factor);
            if (lift_completed)
            {
                lift_completed = moveCartesianInSegments(
                    arm,
                    clearance_pose,
                    lift_pose,
                    lift_retract_segments,
                    "Retracting lift",
                    lift_velocity_scaling_factor,
                    lift_acceleration_scaling_factor);
            }
        }
        else if (!lift_completed)
        {
            lift_completed = moveCartesian(
                arm,
                lift_pose,
                0.95,
                lift_velocity_scaling_factor,
                lift_acceleration_scaling_factor);
        }
    }

    if (!lift_completed &&
        !direct_carry_after_grasp &&
        !preset_carry_after_grasp)
    {
        RCLCPP_WARN(
            node->get_logger(),
            "Cartesian lift was incomplete. Falling back to a "
            "collision-aware IK joint goal for the same lift pose.");
        arm.setMaxVelocityScalingFactor(
            lift_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            lift_acceleration_scaling_factor);
        lift_completed = planAndExecutePose(
            arm,
            node,
            compute_ik_client,
            lift_pose,
            "tcp_link");
        arm.setMaxVelocityScalingFactor(
            arm_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            arm_acceleration_scaling_factor);
    }

    if (!lift_completed)
    {
        if (preset_carry_after_grasp &&
            dynamic_carry_target_selection)
        {
            publish_carry_status(
                "FAILED_HOLDING",
                "carry_execution_failed_gripper_hold_preserved",
                &selected_carry_metrics);
        }
        RCLCPP_ERROR(
            node->get_logger(),
            preset_carry_after_grasp
                ? dynamic_carry_target_selection
                    ? "Dynamic carry motion failed after closure; "
                      "preserving the latched gripper hold and stopping "
                      "the task."
                    : "Preset carry motion failed after closure; "
                      "preserving the latched gripper hold and stopping "
                      "the task."
                : direct_carry_after_grasp
                ? "Direct carry motion failed after closure; preserving "
                  "the latched gripper hold and stopping the task."
                : "Lift motion failed.");

        if (!direct_carry_after_grasp &&
            !preset_carry_after_grasp)
        {
            force_manager.stopEffort();
            force_manager.switchToPositionControl();
        }

        return finish(1);
    }

    RCLCPP_INFO(
        node->get_logger(),
        "%s hold test for %.1f seconds",
        (preset_carry_completed || direct_carry_completed)
            ? "Carry-pose" : "Object",
        hold_after_lift_seconds);

    std::this_thread::sleep_for(
        std::chrono::duration<double>(
            hold_after_lift_seconds));

    MoveGroupInterface::Plan perceived_pre_place_plan;
    bool perceived_pre_place_planned = false;
    bool pickup_platform_removed_for_support = false;
    geometry_msgs::msg::Pose platform_support_approach_pose;
    tf2::Vector3 perceived_platform_normal(0.0, 0.0, 1.0);
    if (perception_guided_place_after_carry)
    {
        publish_carry_status(
            "PLATFORM_SEARCHING",
            "base_must_remain_stationary_unique_marker_582_required",
            &selected_carry_metrics);
        RCLCPP_INFO(
            node->get_logger(),
            "9. Starting post-carry platform search. The bag and platform "
            "temporarily share marker ID 582, so perception must report "
            "exactly one image detection outside the carried-bag exclusion "
            "radius before any place motion is planned.");
        arm.setMaxVelocityScalingFactor(carry_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            carry_acceleration_scaling_factor);
        const auto platform_top = scanForPlatformPose(
            arm,
            node,
            compute_ik_client,
            platform_perception_start_client,
            platform_perception_reset_client,
            platform_perception_stop_client,
            platform_direct_arm_client,
            platform_state_validity_client,
            platform_pose_inbox,
            arm_joint_names,
            platform_scan_yaw_offsets,
            platform_scan_tcp_z_offsets,
            platform_scan_tcp_tilt_offsets,
            platform_direct_joint1_scan_offsets,
            bag_pose_frame,
            platform_pose_max_age,
            platform_scan_dwell_seconds,
            dynamic_carry_ik_timeout,
            dynamic_carry_min_joint_limit_margin,
            platform_scan_max_total_joint_motion,
            max_carry_wrist_rotation,
            dynamic_carry_max_joint6_velocity,
            dynamic_carry_max_joint6_acceleration,
            platform_scan_joint6_target,
            platform_scan_joint6_target_tolerance,
            platform_direct_joint1_max_velocity,
            platform_direct_joint1_max_acceleration,
            platform_direct_joint1_collision_sample_step,
            platform_direct_joint1_goal_tolerance);
        if (!platform_top)
        {
            publish_carry_status(
                "FAILED_HOLDING",
                "platform_marker_missing_ambiguous_or_scan_unsafe",
                &selected_carry_metrics);
            RCLCPP_ERROR(
                node->get_logger(),
                "No unambiguous platform top pose was found. The arm "
                "remains loaded and the gripper hold is preserved.");
            return finish(1);
        }

        RCLCPP_INFO(
            node->get_logger(),
            "Platform locked; switching only the loaded placement stages "
            "to velocity scale=%.4f and acceleration scale=%.6f.",
            platform_place_velocity_scaling_factor,
            platform_place_acceleration_scaling_factor);
        arm.setMaxVelocityScalingFactor(
            platform_place_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            platform_place_acceleration_scaling_factor);

        if (!scene.applyCollisionObject(makePlatformFromTopPose(
                *platform_top,
                perceived_platform_size_x,
                perceived_platform_size_y,
                perceived_platform_size_z)))
        {
            publish_carry_status(
                "FAILED_HOLDING",
                "perceived_platform_collision_model_failed",
                &selected_carry_metrics);
            RCLCPP_ERROR(
                node->get_logger(),
                "Could not add the perceived rectangular platform to the "
                "planning scene; refusing to move the loaded arm.");
            return finish(1);
        }
        std::this_thread::sleep_for(300ms);

        if (add_mounted_scene_collision &&
            platform_remove_pickup_collision_for_support)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "Removing only the conservative pickup-platform surface "
                "after loaded platform search so the bag may establish "
                "support on the measured delivery platform. Go2, mount, "
                "and perceived delivery-platform collision models remain "
                "active.");
            scene.removeCollisionObjects({platform.id});
            pickup_platform_removed_for_support = true;
            std::this_thread::sleep_for(300ms);
        }

        tf2::Quaternion platform_orientation;
        tf2::fromMsg(
            platform_top->pose.orientation,
            platform_orientation);
        if (platform_orientation.length2() < 1.0e-12)
        {
            return finish(1);
        }
        platform_orientation.normalize();
        perceived_platform_normal = tf2::quatRotate(
            platform_orientation,
            tf2::Vector3(0.0, 0.0, 1.0));
        perceived_platform_normal.normalize();

        double platform_roll = 0.0;
        double platform_pitch = 0.0;
        double platform_yaw = 0.0;
        tf2::Matrix3x3(platform_orientation).getRPY(
            platform_roll,
            platform_pitch,
            platform_yaw);
        (void)platform_roll;
        (void)platform_pitch;
        (void)platform_yaw;

        tf2::Quaternion bag_orientation_at_grasp;
        bag_orientation_at_grasp.setRPY(0.0, 0.0, bag_yaw);
        bag_orientation_at_grasp.normalize();
        tf2::Transform base_to_bag_at_grasp(
            bag_orientation_at_grasp,
            tf2::Vector3(bag_x, bag_y, bag_ground_z));
        tf2::Quaternion grasp_tcp_orientation;
        tf2::fromMsg(grasp_pose.orientation, grasp_tcp_orientation);
        grasp_tcp_orientation.normalize();
        tf2::Transform base_to_tcp_at_grasp(
            grasp_tcp_orientation,
            tf2::Vector3(
                grasp_pose.position.x,
                grasp_pose.position.y,
                grasp_pose.position.z));
        const tf2::Transform bag_to_tcp =
            base_to_bag_at_grasp.inverseTimes(base_to_tcp_at_grasp);

        const tf2::Vector3 platform_top_position(
            platform_top->pose.position.x,
            platform_top->pose.position.y,
            platform_top->pose.position.z);
        const auto target_inside_workspace =
            [&](const geometry_msgs::msg::Pose& pose)
            {
                return pose.position.x >= workspace_min_x &&
                    pose.position.x <= workspace_max_x &&
                    pose.position.y >= workspace_min_y &&
                    pose.position.y <= workspace_max_y &&
                    pose.position.z >= workspace_min_z &&
                    pose.position.z <= workspace_max_z;
            };
        const auto current_joints = arm.getCurrentJointValues();
        std::map<std::string, double> seed;
        if (current_joints.size() != arm_joint_names.size())
        {
            return finish(1);
        }
        for (std::size_t index = 0;
             index < arm_joint_names.size();
             ++index)
        {
            seed[arm_joint_names[index]] = current_joints[index];
        }
        std::optional<CarryTrajectoryMetrics> pre_place_metrics;
        double selected_place_bag_yaw = 0.0;
        double selected_place_offset_x = 0.0;
        double selected_place_offset_y = 0.0;
        double selected_place_edge_clearance_x = 0.0;
        double selected_place_edge_clearance_y = 0.0;
        double selected_fingertip_downward_angle = 0.0;
        double selected_bag_origin_clearance = 0.0;
        double selected_place_offset_scale = 1.0;
        double best_place_score = std::numeric_limits<double>::infinity();
        std::size_t footprint_rejections = 0;
        std::size_t release_orientation_rejections = 0;
        std::size_t workspace_rejections = 0;
        std::size_t ik_rejections = 0;
        std::size_t margin_rejections = 0;
        std::size_t planning_rejections = 0;
        std::size_t stability_rejections = 0;
        constexpr double pi = 3.14159265358979323846;

        for (int candidate_index = 0;
             candidate_index < platform_place_yaw_candidate_count;
             ++candidate_index)
        {
            const double candidate_bag_yaw =
                -pi + 2.0 * pi * static_cast<double>(candidate_index) /
                    static_cast<double>(platform_place_yaw_candidate_count);

            tf2::Quaternion upright_candidate_bag_orientation;
            upright_candidate_bag_orientation.setRPY(
                0.0, 0.0, candidate_bag_yaw);
            upright_candidate_bag_orientation.normalize();
            tf2::Quaternion release_tcp_orientation =
                upright_candidate_bag_orientation *
                bag_to_tcp.getRotation();
            release_tcp_orientation.normalize();
            const tf2::Vector3 current_opening_axis = tf2::quatRotate(
                release_tcp_orientation,
                tf2::Vector3(0.0, 1.0, 0.0));
            const tf2::Vector3 current_fingertip_axis = tf2::quatRotate(
                release_tcp_orientation,
                tf2::Vector3(0.0, 0.0, 1.0));
            const double current_fingertip_upward_angle = std::atan2(
                perceived_platform_normal.dot(current_fingertip_axis),
                perceived_platform_normal.dot(current_opening_axis));
            tf2::Quaternion local_fingertip_down_rotation;
            local_fingertip_down_rotation.setRPY(
                current_fingertip_upward_angle +
                    platform_release_fingertip_downward_angle,
                0.0,
                0.0);
            release_tcp_orientation *= local_fingertip_down_rotation;
            release_tcp_orientation.normalize();
            tf2::Quaternion release_bag_orientation =
                release_tcp_orientation *
                bag_to_tcp.getRotation().inverse();
            release_bag_orientation.normalize();

            const tf2::Vector3 release_opening_axis = tf2::quatRotate(
                release_tcp_orientation,
                tf2::Vector3(0.0, 1.0, 0.0));
            const tf2::Vector3 release_fingertip_axis = tf2::quatRotate(
                release_tcp_orientation,
                tf2::Vector3(0.0, 0.0, 1.0));
            const double release_opening_axis_alignment =
                perceived_platform_normal.dot(release_opening_axis);
            const double release_fingertip_downward_component =
                -perceived_platform_normal.dot(release_fingertip_axis);
            const double required_fingertip_downward_component =
                std::sin(platform_release_fingertip_downward_angle);
            if (release_fingertip_downward_component <
                    required_fingertip_downward_component - 1.0e-6 ||
                release_opening_axis_alignment <
                    std::cos(
                        platform_release_fingertip_downward_angle +
                        0.03) - 1.0e-6)
            {
                ++release_orientation_rejections;
                continue;
            }

            tf2::Quaternion platform_to_release_bag =
                platform_orientation.inverse() *
                release_bag_orientation;
            platform_to_release_bag.normalize();
            const tf2::Matrix3x3 relative_rotation(
                platform_to_release_bag);
            const double footprint_half_x =
                bag_length / 2.0 *
                    std::abs(relative_rotation[0][0]) +
                bag_depth / 2.0 *
                    std::abs(relative_rotation[0][1]) +
                bag_height / 2.0 *
                    std::abs(relative_rotation[0][2]);
            const double footprint_half_y =
                bag_length / 2.0 *
                    std::abs(relative_rotation[1][0]) +
                bag_depth / 2.0 *
                    std::abs(relative_rotation[1][1]) +
                bag_height / 2.0 *
                    std::abs(relative_rotation[1][2]);
            const double body_center_shift_x =
                bag_height / 2.0 * relative_rotation[0][2];
            const double body_center_shift_y =
                bag_height / 2.0 * relative_rotation[1][2];
            const double minimum_body_normal_projection =
                -bag_length / 2.0 *
                    std::abs(relative_rotation[2][0]) -
                bag_depth / 2.0 *
                    std::abs(relative_rotation[2][1]) +
                std::min(
                    0.0,
                    bag_height * relative_rotation[2][2]);
            const double bag_origin_clearance =
                place_release_clearance -
                minimum_body_normal_projection;
            const double allowable_offset_x =
                perceived_platform_size_x / 2.0 -
                platform_edge_margin - footprint_half_x;
            const double allowable_offset_y =
                perceived_platform_size_y / 2.0 -
                platform_edge_margin - footprint_half_y;
            if (allowable_offset_x < 0.0 || allowable_offset_y < 0.0)
            {
                ++footprint_rejections;
                continue;
            }

            const double preferred_body_center_offset_x = std::clamp(
                platform_place_offset_x + body_center_shift_x,
                -allowable_offset_x,
                allowable_offset_x);
            const double preferred_body_center_offset_y = std::clamp(
                platform_place_offset_y + body_center_shift_y,
                -allowable_offset_y,
                allowable_offset_y);

            // Preserve the calibrated edge-biased landing point as the first
            // choice.  If that exact 6-D pose has no collision-aware IK,
            // progressively move the bag body centre toward the platform
            // centre.  Every fallback is still checked against the complete
            // footprint, workspace, joint-margin, collision, and loaded-arm
            // trajectory envelope before it can be selected.
            for (const double offset_scale :
                 platform_place_offset_fallback_scales)
            {
            const double candidate_offset_x =
                offset_scale * preferred_body_center_offset_x -
                body_center_shift_x;
            const double candidate_offset_y =
                offset_scale * preferred_body_center_offset_y -
                body_center_shift_y;
            const tf2::Vector3 platform_place_offset = tf2::quatRotate(
                platform_orientation,
                tf2::Vector3(
                    candidate_offset_x,
                    candidate_offset_y,
                    0.0));

            const tf2::Transform candidate_base_to_bag(
                release_bag_orientation,
                platform_top_position +
                    platform_place_offset +
                    perceived_platform_normal * bag_origin_clearance);
            const tf2::Transform candidate_base_to_tcp =
                candidate_base_to_bag * bag_to_tcp;

            geometry_msgs::msg::Pose candidate_place_pose;
            candidate_place_pose.position.x =
                candidate_base_to_tcp.getOrigin().x();
            candidate_place_pose.position.y =
                candidate_base_to_tcp.getOrigin().y();
            candidate_place_pose.position.z =
                candidate_base_to_tcp.getOrigin().z();
            candidate_place_pose.orientation = tf2::toMsg(
                candidate_base_to_tcp.getRotation());

            const double horizontal_radius = std::hypot(
                candidate_place_pose.position.x,
                candidate_place_pose.position.y);
            if (horizontal_radius <
                platform_place_side_approach_distance + 1.0e-3)
            {
                ++workspace_rejections;
                continue;
            }
            geometry_msgs::msg::Pose candidate_support_approach_pose =
                candidate_place_pose;
            candidate_support_approach_pose.position.x +=
                perceived_platform_normal.x() *
                platform_support_approach_height;
            candidate_support_approach_pose.position.y +=
                perceived_platform_normal.y() *
                platform_support_approach_height;
            candidate_support_approach_pose.position.z +=
                perceived_platform_normal.z() *
                platform_support_approach_height;
            geometry_msgs::msg::Pose candidate_pre_place_pose =
                candidate_support_approach_pose;
            candidate_pre_place_pose.position.x -=
                platform_place_side_approach_distance *
                candidate_place_pose.position.x / horizontal_radius;
            candidate_pre_place_pose.position.y -=
                platform_place_side_approach_distance *
                candidate_place_pose.position.y / horizontal_radius;

            if (!target_inside_workspace(candidate_place_pose) ||
                !target_inside_workspace(candidate_support_approach_pose) ||
                !target_inside_workspace(candidate_pre_place_pose))
            {
                ++workspace_rejections;
                continue;
            }

            const auto pre_place_target = requestCollisionAwareIKTarget(
                node,
                compute_ik_client,
                arm.getName(),
                candidate_pre_place_pose,
                "tcp_link",
                seed,
                platform_place_ik_timeout);
            if (!pre_place_target)
            {
                ++ik_rejections;
                continue;
            }
            const auto release_target = requestCollisionAwareIKTarget(
                node,
                compute_ik_client,
                arm.getName(),
                candidate_support_approach_pose,
                "tcp_link",
                *pre_place_target,
                platform_place_ik_timeout);
            if (!release_target)
            {
                ++ik_rejections;
                continue;
            }
            const auto support_target = requestCollisionAwareIKTarget(
                node,
                compute_ik_client,
                arm.getName(),
                candidate_place_pose,
                "tcp_link",
                *release_target,
                platform_place_ik_timeout);
            if (!support_target)
            {
                ++ik_rejections;
                continue;
            }
            if (minimumPhysicalJointMargin(*pre_place_target) <
                    dynamic_carry_min_joint_limit_margin ||
                minimumPhysicalJointMargin(*release_target) <
                    dynamic_carry_min_joint_limit_margin ||
                minimumPhysicalJointMargin(*support_target) <
                    dynamic_carry_min_joint_limit_margin)
            {
                ++margin_rejections;
                continue;
            }

            MoveGroupInterface::Plan candidate_plan;
            if (!planJointTarget(
                    arm,
                    *pre_place_target,
                    candidate_plan,
                    max_carry_wrist_rotation))
            {
                ++planning_rejections;
                continue;
            }
            const auto candidate_metrics = evaluateCarryTrajectory(
                arm, candidate_plan.trajectory_);
            if (!candidate_metrics)
            {
                ++stability_rejections;
                continue;
            }
            double side_joint_motion = 0.0;
            for (const auto& joint_name : arm_joint_names)
            {
                side_joint_motion += std::abs(
                    support_target->at(joint_name) -
                    pre_place_target->at(joint_name));
            }
            const double complete_joint_motion =
                candidate_metrics->total_joint_motion +
                side_joint_motion;
            const bool candidate_stable =
                candidate_metrics->maximum_vertical_tilt <=
                    platform_place_max_vertical_tilt + 1.0e-6 &&
                candidate_metrics->maximum_joint6_velocity <=
                    dynamic_carry_max_joint6_velocity + 1.0e-6 &&
                candidate_metrics->maximum_joint6_acceleration <=
                    dynamic_carry_max_joint6_acceleration + 1.0e-6 &&
                complete_joint_motion <=
                    dynamic_carry_max_total_joint_motion + 1.0e-6 &&
                trajectoryPreservesVerticalGripper(
                    arm,
                    candidate_plan.trajectory_,
                    candidate_place_pose.orientation,
                    preset_carry_max_orientation_deviation,
                    platform_place_max_vertical_tilt,
                    true);
            if (!candidate_stable)
            {
                ++stability_rejections;
                continue;
            }

            const double score = complete_joint_motion;
            RCLCPP_INFO(
                node->get_logger(),
                "Platform place candidate yaw=%+.3f, offset scale=%.2f "
                "accepted: score=%.3f, local offset=(%+.4f, %+.4f), "
                "edge clearance=(%.4f, "
                "%.4f), fingertip downward angle=%.3f rad, horizontal "
                "approach=%.3f m, support descent=%.3f m, lowest-body "
                "clearance=%.3f m.",
                candidate_bag_yaw,
                offset_scale,
                score,
                candidate_offset_x,
                candidate_offset_y,
                perceived_platform_size_x / 2.0 -
                    std::abs(
                        candidate_offset_x + body_center_shift_x) -
                    footprint_half_x,
                perceived_platform_size_y / 2.0 -
                    std::abs(
                        candidate_offset_y + body_center_shift_y) -
                    footprint_half_y,
                std::asin(std::clamp(
                    release_fingertip_downward_component,
                    -1.0,
                    1.0)),
                platform_place_side_approach_distance,
                platform_support_approach_height,
                place_release_clearance);
            if (score < best_place_score)
            {
                best_place_score = score;
                perceived_pre_place_plan = std::move(candidate_plan);
                pre_place_metrics = candidate_metrics;
                place_pose = candidate_place_pose;
                side_transfer_pose = candidate_pre_place_pose;
                platform_support_approach_pose =
                    candidate_support_approach_pose;
                selected_place_bag_yaw = candidate_bag_yaw;
                selected_place_offset_x = candidate_offset_x;
                selected_place_offset_y = candidate_offset_y;
                selected_place_edge_clearance_x =
                    perceived_platform_size_x / 2.0 -
                    std::abs(
                        candidate_offset_x + body_center_shift_x) -
                    footprint_half_x;
                selected_place_edge_clearance_y =
                    perceived_platform_size_y / 2.0 -
                    std::abs(
                        candidate_offset_y + body_center_shift_y) -
                    footprint_half_y;
                selected_fingertip_downward_angle = std::asin(std::clamp(
                    release_fingertip_downward_component,
                    -1.0,
                    1.0));
                selected_bag_origin_clearance = bag_origin_clearance;
                selected_place_offset_scale = offset_scale;
                perceived_pre_place_planned = true;
            }
            // The scales are ordered from the calibrated position inward.
            // Once this yaw has a fully safe candidate, do not replace it
            // with a less preferred centre-shifted landing point.
            break;
            }
        }

        if (!perceived_pre_place_planned)
        {
            publish_carry_status(
                "FAILED_HOLDING",
                "platform_found_but_complete_pre_place_path_unsafe",
                &selected_carry_metrics);
            RCLCPP_ERROR(
                node->get_logger(),
                "Platform was found, but no upright horizontal-side-place "
                "candidate passed the complete loaded-arm envelope: "
                "release_orientation=%zu, footprint=%zu, workspace=%zu, "
                "IK=%zu, margin=%zu, planning=%zu, stability=%zu.",
                release_orientation_rejections,
                footprint_rejections,
                workspace_rejections,
                ik_rejections,
                margin_rejections,
                planning_rejections,
                stability_rejections);
            return finish(1);
        }
        publish_carry_status(
            "PLATFORM_FOUND",
            "unique_marker_582_and_upright_side_place_path_validated",
            pre_place_metrics ? &(*pre_place_metrics) : nullptr);
        RCLCPP_INFO(
            node->get_logger(),
            "Platform top=(%.3f, %.3f, %.3f); release TCP=(%.3f, "
            "%.3f, %.3f), selected upright bag yaw=%+.3f, platform "
            "local offset=(%+.4f, %+.4f), offset scale=%.2f, edge "
            "clearance=(%.4f, "
            "%.4f), fingertip downward angle=%.3f rad, horizontal side "
            "approach=%.3f m, support approach height=%.3f m, tilted "
            "bag-origin clearance=%.3f m, lowest-body clearance=%.3f m.",
            platform_top->pose.position.x,
            platform_top->pose.position.y,
            platform_top->pose.position.z,
            place_pose.position.x,
            place_pose.position.y,
            place_pose.position.z,
            selected_place_bag_yaw,
            selected_place_offset_x,
            selected_place_offset_y,
            selected_place_offset_scale,
            selected_place_edge_clearance_x,
            selected_place_edge_clearance_y,
            selected_fingertip_downward_angle,
            platform_place_side_approach_distance,
            platform_support_approach_height,
            selected_bag_origin_clearance,
            place_release_clearance);
    }

    if (!place_after_pick && return_to_grasp_before_release)
    {
        bool lowered_to_grasp = false;
        if (preset_carry_completed)
        {
            RCLCPP_INFO(
                node->get_logger(),
                dynamic_carry_target_selection
                    ? "9. Pick-only stage: returning from the selected "
                      "dynamic carry target to the captured grasp joints "
                      "before release."
                    : "9. Pick-only stage: returning from the taught "
                      "carry preset to the captured grasp joints before "
                      "release.");
            arm.setMaxVelocityScalingFactor(
                carry_velocity_scaling_factor);
            arm.setMaxAccelerationScalingFactor(
                carry_acceleration_scaling_factor);
            MoveGroupInterface::Plan return_to_grasp_plan;
            lowered_to_grasp = planJointTarget(
                    arm,
                    grasp_joint_target,
                    return_to_grasp_plan,
                    max_carry_wrist_rotation) &&
                trajectoryPreservesVerticalGripper(
                    arm,
                    return_to_grasp_plan.trajectory_,
                    grasp_pose.orientation,
                    preset_carry_max_orientation_deviation,
                    preset_carry_max_vertical_tilt,
                    preset_carry_allow_vertical_axis_rotation) &&
                arm.execute(return_to_grasp_plan) ==
                    moveit::core::MoveItErrorCode::SUCCESS;
            arm.stop();
            arm.setMaxVelocityScalingFactor(
                arm_velocity_scaling_factor);
            arm.setMaxAccelerationScalingFactor(
                arm_acceleration_scaling_factor);
        }
        else if (direct_carry_completed)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "9. Pick-only stage: returning from the carry pose to "
                "the grasp pose with the same vertical TCP orientation "
                "before release.");
            moveit_msgs::msg::RobotTrajectory return_to_grasp_plan;
            lowered_to_grasp = planCartesian(
                arm,
                grasp_pose,
                return_to_grasp_plan,
                direct_carry_cartesian_required_fraction,
                carry_velocity_scaling_factor,
                carry_acceleration_scaling_factor) &&
                trajectoryJoint6WithinLimit(
                    return_to_grasp_plan,
                    max_carry_wrist_rotation) &&
                trajectoryPreservesVerticalGripper(
                    arm,
                    return_to_grasp_plan,
                    grasp_pose.orientation,
                    direct_carry_max_orientation_deviation,
                    direct_carry_max_vertical_tilt) &&
                arm.execute(return_to_grasp_plan) ==
                    moveit::core::MoveItErrorCode::SUCCESS;
            arm.stop();
        }
        else
        {
            RCLCPP_INFO(
                node->get_logger(),
                "9. Pick-only stage: lowering the bag back to the grasp "
                "height before release");
            lowered_to_grasp = moveCartesian(
                arm,
                grasp_pose,
                0.95,
                lift_velocity_scaling_factor,
                lift_acceleration_scaling_factor);
            if (!lowered_to_grasp)
            {
                RCLCPP_WARN(
                    node->get_logger(),
                    "Cartesian lowering was incomplete. Falling back to "
                    "a collision-aware IK joint goal for the grasp pose.");
                arm.setMaxVelocityScalingFactor(
                    lift_velocity_scaling_factor);
                arm.setMaxAccelerationScalingFactor(
                    lift_acceleration_scaling_factor);
                lowered_to_grasp = planAndExecutePose(
                    arm,
                    node,
                    compute_ik_client,
                    grasp_pose,
                    "tcp_link");
                arm.setMaxVelocityScalingFactor(
                    arm_velocity_scaling_factor);
                arm.setMaxAccelerationScalingFactor(
                    arm_acceleration_scaling_factor);
            }
        }
        if (!lowered_to_grasp)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Failed to lower the bag before pick-only release. "
                "Keeping the gripper hold active.");
            return finish(1);
        }
    }

    if (place_after_pick)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Using dedicated loaded-place scaling: velocity=%.4f, "
            "acceleration=%.6f",
            platform_place_velocity_scaling_factor,
            platform_place_acceleration_scaling_factor);
        arm.setMaxVelocityScalingFactor(
            platform_place_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            platform_place_acceleration_scaling_factor);

        if (post_lift_joint5_raise_angle > 0.0)
        {
            const std::vector<double> current_joint_values =
                arm.getCurrentJointValues();

            if (current_joint_values.size() != arm_joint_names.size())
            {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Cannot read all six arm joints before the joint5 "
                    "post-lift raise.");
                force_manager.stopEffort();
                force_manager.switchToPositionControl();
                return finish(1);
            }

            std::map<std::string, double> post_lift_raise_target;
            for (std::size_t index = 0;
                 index < arm_joint_names.size();
                 ++index)
            {
                post_lift_raise_target[arm_joint_names[index]] =
                    current_joint_values[index];
            }

            const double joint5_start =
                post_lift_raise_target.at("joint5");
            const double joint5_target =
                joint5_start - post_lift_joint5_raise_angle;
            post_lift_raise_target["joint5"] = joint5_target;

            RCLCPP_INFO(
                node->get_logger(),
                "9. Raising joint5 after lift before rotation: "
                "start=%.3f, target=%.3f, raise angle=%.3f rad",
                joint5_start,
                joint5_target,
                post_lift_joint5_raise_angle);

            if (!planAndExecuteJointTarget(
                    arm,
                    post_lift_raise_target,
                    max_carry_wrist_rotation))
            {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Failed to raise joint5 after lifting the bag.");
                force_manager.stopEffort();
                force_manager.switchToPositionControl();
                return finish(1);
            }
        }

        if (perception_guided_place_after_carry)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "10. Executing the prevalidated loaded-arm path to the "
                "perceived platform pre-place pose.");
            if (!perceived_pre_place_planned ||
                arm.execute(perceived_pre_place_plan) !=
                    moveit::core::MoveItErrorCode::SUCCESS)
            {
                arm.stop();
                publish_carry_status(
                    "FAILED_HOLDING",
                    "pre_place_execution_failed_hold_preserved",
                    &selected_carry_metrics);
                return finish(1);
            }
            arm.stop();
            std::this_thread::sleep_for(300ms);
        }
        else if (use_preset_place_joints)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "10. Holding %.2f N per finger while moving to "
                "the joint5-shaped side-platform centre high target "
                "(joint5=%.3f)",
                gripper_force,
                carry_high_target.at("joint5"));

            if (!planAndExecuteJointTarget(
                    arm,
                    carry_high_target,
                    max_carry_wrist_rotation))
            {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Failed to reach the preset high place joints.");
                force_manager.stopEffort();
                force_manager.switchToPositionControl();
                return finish(1);
            }
        }
        else
        {
            RCLCPP_INFO(
                node->get_logger(),
                "10. Carrying bag directly to the Go2-side platform "
                "clearance pose while preserving the grasp TCP "
                "orientation (destination=(%.3f, %.3f, "
                "ground_z=%.3f))",
                place_x,
                place_y,
                place_ground_z);

            if (!moveCartesian(
                    arm,
                    side_transfer_pose,
                    0.95,
                    platform_place_velocity_scaling_factor,
                    platform_place_acceleration_scaling_factor))
            {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Failed to compute the constant-orientation Cartesian "
                    "side transfer.");
                force_manager.stopEffort();
                force_manager.switchToPositionControl();
                return finish(1);
            }
        }

        if (perception_guided_place_after_carry)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "11. Planning the complete horizontal side advance from "
                "the base-side pre-place point to the elevated support "
                "approach; no partial Cartesian path may run.");
            moveit_msgs::msg::RobotTrajectory platform_side_advance_plan;
            const bool side_advance_planned = planCartesian(
                arm,
                platform_support_approach_pose,
                platform_side_advance_plan,
                1.0,
                platform_place_velocity_scaling_factor,
                platform_place_acceleration_scaling_factor);
            const auto side_advance_metrics = side_advance_planned
                ? evaluateCarryTrajectory(arm, platform_side_advance_plan)
                : std::nullopt;
            const bool side_advance_safe = side_advance_planned &&
                side_advance_metrics &&
                side_advance_metrics->maximum_vertical_tilt <=
                    platform_place_max_vertical_tilt + 1.0e-6 &&
                side_advance_metrics->maximum_joint6_delta <=
                    max_carry_wrist_rotation + 1.0e-6 &&
                side_advance_metrics->maximum_joint6_velocity <=
                    dynamic_carry_max_joint6_velocity + 1.0e-6 &&
                side_advance_metrics->maximum_joint6_acceleration <=
                    dynamic_carry_max_joint6_acceleration + 1.0e-6 &&
                trajectoryPreservesVerticalGripper(
                    arm,
                    platform_side_advance_plan,
                    platform_support_approach_pose.orientation,
                    preset_carry_max_orientation_deviation,
                    platform_place_max_vertical_tilt,
                    true) &&
                trajectoryMaintainsDownwardReleaseFingertips(
                    arm,
                    platform_side_advance_plan,
                    perceived_platform_normal,
                    platform_release_minimum_fingertip_downward_angle);
            if (!side_advance_safe ||
                arm.execute(platform_side_advance_plan) !=
                    moveit::core::MoveItErrorCode::SUCCESS)
            {
                arm.stop();
                publish_carry_status(
                    "FAILED_HOLDING",
                    "platform_horizontal_side_advance_failed_hold_preserved",
                    &selected_carry_metrics);
                RCLCPP_ERROR(
                    node->get_logger(),
                    "The complete horizontal platform side advance was "
                    "unavailable or failed; preserving the loaded gripper "
                    "hold.");
                return finish(1);
            }
            arm.stop();

            RCLCPP_INFO(
                node->get_logger(),
                "11.2. Descending %.3f m along the measured platform "
                "normal in %d complete Cartesian segments until the "
                "lowest rigid-bag point is %.3f m above the top surface.",
                platform_support_approach_height,
                platform_support_descent_steps,
                place_release_clearance);
            if (!moveCartesianInSegments(
                    arm,
                    platform_support_approach_pose,
                    place_pose,
                    platform_support_descent_steps,
                    "Platform support descent",
                    platform_place_velocity_scaling_factor,
                    platform_place_acceleration_scaling_factor,
                    1.0))
            {
                arm.stop();
                publish_carry_status(
                    "FAILED_HOLDING",
                    "platform_support_descent_failed_hold_preserved",
                    &selected_carry_metrics);
                RCLCPP_ERROR(
                    node->get_logger(),
                    "The complete platform-normal support descent failed; "
                    "preserving the loaded gripper hold.");
                return finish(1);
            }
            arm.stop();
            publish_carry_status(
                "PLACE_REACHED",
                "bag_bottom_at_support_clearance_release_pending",
                side_advance_metrics
                    ? &(*side_advance_metrics) : nullptr);
        }
        else if (use_preset_place_joints)
        {
            RCLCPP_INFO(
                node->get_logger(),
                "11. Keeping gripper effort active while moving "
                "joint1..joint6 to the preset release target");

            if (!planAndExecuteJointTarget(
                    arm,
                    preset_release_target,
                    max_carry_wrist_rotation))
            {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Failed to reach the preset release joints.");
                force_manager.stopEffort();
                force_manager.switchToPositionControl();
                return finish(1);
            }
        }
        else
        {
            RCLCPP_INFO(
                node->get_logger(),
                "11. Lowering bag in %d segments to %.3f m above "
                "the side platform",
                place_descent_steps,
                place_release_clearance);

            if (!moveCartesianInSegments(
                    arm,
                    side_transfer_pose,
                    place_pose,
                    place_descent_steps,
                    "Place descent",
                    platform_place_velocity_scaling_factor,
                    platform_place_acceleration_scaling_factor))
            {
                RCLCPP_ERROR(
                    node->get_logger(),
                    "Failed to lower the bag to the side platform.");
                force_manager.stopEffort();
                force_manager.switchToPositionControl();
                return finish(1);
            }
        }

        arm.setMaxVelocityScalingFactor(
            arm_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            arm_acceleration_scaling_factor);

        RCLCPP_INFO(
            node->get_logger(),
            "Holding the collision-modeled support-clearance pose for %.2f "
            "seconds before the measured physical height correction",
            pre_release_settle_seconds);
        std::this_thread::sleep_for(
            std::chrono::duration<double>(
                pre_release_settle_seconds));
    }

    if (place_after_pick && moveit_object_attached)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "11.4. Detaching the MoveIt bag only after the physical "
            "release pose has been reached");
        arm.detachObject("takeaway_bag");
        scene.removeCollisionObjects(
            {"takeaway_bag"});
        moveit_object_attached = false;
        std::this_thread::sleep_for(300ms);
    }

    if (perception_guided_place_after_carry &&
        platform_physical_support_extra_descent > 1.0e-6)
    {
        const geometry_msgs::msg::Pose physical_support_start_pose =
            arm.getCurrentPose("tcp_link").pose;
        geometry_msgs::msg::Pose physical_support_pose =
            physical_support_start_pose;
        physical_support_pose.position.x -=
            perceived_platform_normal.x() *
            platform_physical_support_extra_descent;
        physical_support_pose.position.y -=
            perceived_platform_normal.y() *
            platform_physical_support_extra_descent;
        physical_support_pose.position.z -=
            perceived_platform_normal.z() *
            platform_physical_support_extra_descent;

        RCLCPP_WARN(
            node->get_logger(),
            "11.6. Applying the measured physical support-height "
            "correction: descending an additional %.3f m along the "
            "negative platform normal in %d complete segments while the "
            "real gripper effort hold remains latched. The virtual bag is "
            "detached, but robot/camera links and the measured platform "
            "remain collision checked.",
            platform_physical_support_extra_descent,
            platform_physical_support_extra_descent_steps);
        if (!moveCartesianInSegments(
                arm,
                physical_support_start_pose,
                physical_support_pose,
                platform_physical_support_extra_descent_steps,
                "Physical platform-support calibration descent",
                platform_place_velocity_scaling_factor,
                platform_place_acceleration_scaling_factor,
                1.0))
        {
            arm.stop();
            publish_carry_status(
                "FAILED_HOLDING",
                "physical_platform_support_descent_failed_hold_preserved",
                &selected_carry_metrics);
            RCLCPP_ERROR(
                node->get_logger(),
                "The measured physical support-height correction failed; "
                "preserving the gripper hold and refusing release/homing.");
            return finish(1);
        }
        arm.stop();
        publish_carry_status(
            "SUPPORT_REACHED",
            "physical_gap_corrected_platform_support_release_pending",
            &selected_carry_metrics);
        RCLCPP_INFO(
            node->get_logger(),
            "Holding the physically corrected support pose for %.2f "
            "seconds before release.",
            platform_physical_support_settle_seconds);
        std::this_thread::sleep_for(
            std::chrono::duration<double>(
                platform_physical_support_settle_seconds));
    }

    if (gazebo_grasp_locked)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "11.5. Removing the transport grasp lock before release");
        if (!setGazeboGraspLock(
                node,
                gazebo_grasp_lock_client,
                false))
        {
            return finish(1);
        }
        gazebo_grasp_locked = false;
        std::this_thread::sleep_for(200ms);
    }

    const double initial_release_half_width =
        perception_guided_place_after_carry
        ? platform_release_extract_half_width
        : gripper_release_open;
    RCLCPP_INFO(
        node->get_logger(),
        perception_guided_place_after_carry
            ? "12. Atomically handing gripper hold to the monotonic "
              "supported-release trajectory; opening first to the %.3f m "
              "extraction half-width so both fingers fit through the "
              "handle before the normal %.3f m opening is restored."
            : "12. Atomically handing gripper hold to the monotonic "
              "release trajectory; release half-width is %.3f m "
              "(normal open half-width %.3f m).",
        initial_release_half_width,
        gripper_release_open);

    if (!force_manager.switchToPositionControl())
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to restore position control.");
        return finish(1);
    }

    std::this_thread::sleep_for(300ms);

    if (!setGripperPosition(
            gripper,
            initial_release_half_width,
            gripper_open_velocity_scale,
            gripper_acceleration_scale))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to open the gripper for release/extraction.");
        return finish(1);
    }

    if (moveit_object_attached)
    {
        arm.detachObject("takeaway_bag");
        scene.removeCollisionObjects(
            {"takeaway_bag"});
    }

    const double post_release_settle_seconds =
        perception_guided_place_after_carry
        ? platform_post_release_settle_seconds
        : 0.5;
    RCLCPP_INFO(
        node->get_logger(),
        "Waiting %.2f seconds for the released payload to settle before "
        "retreat.",
        post_release_settle_seconds);
    std::this_thread::sleep_for(
        std::chrono::duration<double>(
            post_release_settle_seconds));

    if (!place_after_pick && retreat_after_pick_only)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "13. Pick-only stage: retreating horizontally after release");
        if (!moveCartesian(
                arm,
                target_pregrasp_pose,
                0.95,
                arm_velocity_scaling_factor,
                arm_acceleration_scaling_factor))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Pick-only retreat failed; arm remains near the bag.");
            return finish(1);
        }
    }

    if (place_after_pick)
    {
        geometry_msgs::msg::Pose place_retreat_start_pose =
            arm.getCurrentPose().pose;
        tf2::Quaternion place_retreat_orientation;
        tf2::fromMsg(
            place_retreat_start_pose.orientation,
            place_retreat_orientation);

        if (place_retreat_orientation.length2() < 1.0e-12)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Cannot compute the post-place retreat from an invalid "
                "TCP orientation.");
            return finish(1);
        }
        place_retreat_orientation.normalize();

        tf2::Vector3 place_retreat_direction =
            tf2::quatRotate(
                place_retreat_orientation,
                tf2::Vector3(0.0, 0.0, -1.0));
        if (!perception_guided_place_after_carry)
        {
            place_retreat_direction.setZ(0.0);
        }

        if (place_retreat_direction.length2() < 1.0e-8)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "The selected post-place retreat direction is invalid.");
            return finish(1);
        }
        place_retreat_direction.normalize();

        geometry_msgs::msg::Pose place_retreat_pose =
            place_retreat_start_pose;
        place_retreat_pose.position.x +=
            place_retreat_direction.x() *
            place_retreat_distance;
        place_retreat_pose.position.y +=
            place_retreat_direction.y() *
            place_retreat_distance;
        place_retreat_pose.position.z +=
            place_retreat_direction.z() *
            place_retreat_distance;

        RCLCPP_INFO(
            node->get_logger(),
            perception_guided_place_after_carry
                ? "13. Extracting the partially opened gripper %.3f m "
                  "along -TCP local Z in %d complete segments after the "
                  "platform has taken the payload "
                  "(base direction=(%.3f, %.3f, %.3f))"
                : "13. Retracting gripper from front to back %.3f m in %d "
                  "horizontal segments after release "
                  "(world direction=(%.3f, %.3f, %.3f))",
            place_retreat_distance,
            place_retreat_steps,
            place_retreat_direction.x(),
            place_retreat_direction.y(),
            place_retreat_direction.z());

        if (!moveCartesianInSegments(
                arm,
                place_retreat_start_pose,
                place_retreat_pose,
                place_retreat_steps,
                perception_guided_place_after_carry
                    ? "Post-place axial handle extraction"
                    : "Post-place front-to-back retreat",
                platform_extract_velocity_scaling_factor,
                platform_extract_acceleration_scaling_factor,
                perception_guided_place_after_carry ? 1.0 : 0.95))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Post-place retreat failed; "
                "not attempting homing.");
            return finish(1);
        }
    }

    if (perception_guided_place_after_carry)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "13.5. Handle extraction completed; opening from %.3f m to "
            "the normal %.3f m half-width only after the fingers are clear.",
            platform_release_extract_half_width,
            gripper_release_open);
        if (!setGripperPosition(
                gripper,
                gripper_release_open,
                gripper_open_velocity_scale,
                gripper_acceleration_scale))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Handle extraction succeeded but the final normal gripper "
                "opening failed; not attempting homing.");
            return finish(1);
        }
    }

    if (pickup_platform_removed_for_support)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "Restoring the pickup-platform collision surface after handle "
            "extraction and before final homing.");
        if (!scene.applyCollisionObject(
                makeBoxObstacle("base_link", platform)))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Could not restore the pickup-platform collision model; "
                "not attempting homing.");
            return finish(1);
        }
        std::this_thread::sleep_for(300ms);
    }

    if (preset_carry_after_grasp &&
        dynamic_carry_target_selection)
    {
        publish_carry_status(
            "RELEASED",
            "payload_supported_handle_extracted_carry_interlock_clear",
            nullptr);
    }

    if (return_to_zero_after_pick)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "14. Returning arm to final named target '%s'",
            zero_named_target.c_str());

        if (!planAndExecuteNamedTarget(
                arm,
                zero_named_target))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Final homing failed; do not regenerate the pickup platform.");
            return finish(1);
        }
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Pick-place-home cycle completed; next trial is safe to start.");

    return finish(0);
}
