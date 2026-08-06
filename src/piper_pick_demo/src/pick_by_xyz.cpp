#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <controller_manager_msgs/srv/switch_controller.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

using MoveGroupInterface =
    moveit::planning_interface::MoveGroupInterface;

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
};

static moveit_msgs::msg::Constraints makePhysicalPiperJointConstraints(
    double boundary_inset)
{
    const std::map<std::string, std::pair<double, double>> limits{
        {"joint1", {-2.6179, 2.6179}},
        {"joint2", {0.0, 3.14}},
        {"joint3", {-2.967, 0.0}},
        {"joint4", {-1.745, 1.745}},
        {"joint5", {-1.22, 1.22}},
        {"joint6", {-2.09439, 2.09439}}
    };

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
    double max_age_seconds)
{
    std::optional<geometry_msgs::msg::PoseStamped> latest;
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
            yaw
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

static bool planAndExecuteJointTarget(
    MoveGroupInterface& group,
    const std::map<std::string, double>& target_values,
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

    MoveGroupInterface::Plan plan;
    if (group.plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_takeaway_bag"),
            "Failed to plan to the preset arm joint target.");
        return false;
    }

    if (maximum_joint6_delta > 0.0)
    {
        const auto& joint_trajectory =
            plan.trajectory_.joint_trajectory;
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

static bool moveCartesian(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& target,
    double minimum_fraction = 0.95,
    double velocity_scaling_factor = 1.0,
    double acceleration_scaling_factor = 1.0)
{
    group.stop();
    group.clearPoseTargets();
    group.setStartStateToCurrentState();

    std::vector<geometry_msgs::msg::Pose> waypoints{target};

    moveit_msgs::msg::RobotTrajectory trajectory;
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

static bool moveCartesianInSegments(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& start,
    const geometry_msgs::msg::Pose& target,
    int segment_count,
    const std::string& motion_name,
    double velocity_scaling_factor = 1.0,
    double acceleration_scaling_factor = 1.0)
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
                0.95,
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
                    0.95,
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
    attached.object.header.frame_id = "base_link";
    attached.object.id = "takeaway_bag";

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
    attached.object.primitive_poses.push_back(body_pose);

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
        attached.object.primitive_poses.push_back(segment_pose);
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
                    "Preserving the latched PiPER gripper hold after an "
                    "aborted motion. Lock the bridge only after the object "
                    "is externally supported.");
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
            "workspace_max_x", 0.70);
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

    const double grasp_insertion_depth =
        node->declare_parameter<double>(
            "grasp_insertion_depth",
            0.04);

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

    const double gripper_open =
        node->declare_parameter<double>(
            "gripper_open",
            0.035);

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
            (perception_pose_semantics != "bag_origin" &&
             perception_pose_semantics != "handle_center") ||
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
            bag_pose_max_age);
        if (!perception_target)
        {
            rclcpp::shutdown();
            return 1;
        }
        if (perception_pose_semantics == "handle_center")
        {
            const double model_handle_height =
                bag_height +
                handle_diameter / 2.0 -
                handle_mount_overlap +
                handle_outer_width / 2.0;
            bag_x = perception_target->x - grasp_offset_x;
            bag_y = perception_target->y - grasp_offset_y;
            bag_ground_z =
                perception_target->z -
                model_handle_height -
                grasp_offset_z;
            RCLCPP_INFO(
                node->get_logger(),
                "Using direct handle-centre target; derived bag origin "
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
        lift_target_bag_ground_z =
            bag_ground_z + perception_lift_height;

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
        handle_outer_width <= 0.0 || handle_diameter <= 0.0 ||
        handle_mount_overlap < 0.0 ||
        handle_mount_overlap >= handle_diameter / 2.0 ||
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
        arm_velocity_scaling_factor <= 0.0 ||
        arm_velocity_scaling_factor > 1.0 ||
        arm_acceleration_scaling_factor <= 0.0 ||
        arm_acceleration_scaling_factor > 1.0 ||
        place_retreat_distance <= 0.0 ||
        place_descent_steps <= 0 ||
        place_release_clearance < 0.0 ||
        pre_release_settle_seconds < 0.0 ||
        place_retreat_steps <= 0 ||
        (place_after_pick && std::hypot(place_x, place_y) < 1.0e-6) ||
        (place_after_pick &&
         (max_carry_wrist_rotation <= 0.0 ||
          carry_velocity_scaling_factor <= 0.0 ||
          carry_velocity_scaling_factor > 1.0 ||
          carry_acceleration_scaling_factor <= 0.0 ||
          carry_acceleration_scaling_factor > 1.0 ||
          post_lift_joint5_raise_angle < 0.0 ||
          post_lift_joint5_raise_angle > 0.60)) ||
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
            "finite, within +/-0.20 rad, and approximately opposite.");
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
    const auto gazebo_grasp_lock_client =
        node->create_client<std_srvs::srv::SetBool>(
            "/takeaway_bag/set_attached");
    const auto compute_ik_client =
        node->create_client<moveit_msgs::srv::GetPositionIK>(
            "/compute_ik");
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
            drop_platform.id
        });

    if (add_mounted_scene_collision)
    {
        if (!applyMountedSceneCollisionGeometry(
                scene,
                go2_body,
                mount,
                platform,
                drop_platform,
                place_after_pick))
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
            place_after_pick ? ", and side drop platform" : "");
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
        "2. Opening gripper with position control");

    if (!setGripperPosition(
            gripper,
            gripper_open,
            gripper_open_velocity_scale,
            gripper_acceleration_scale))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to open gripper.");
        return finish(1);
    }

    geometry_msgs::msg::Pose handle_pose;
    handle_pose.position.x =
        bag_x + grasp_offset_x;
    handle_pose.position.y =
        bag_y + grasp_offset_y;
    handle_pose.position.z =
        bag_ground_z + bag_height +
        handle_diameter / 2.0 -
        handle_mount_overlap +
        handle_outer_width / 2.0 +
        grasp_offset_z;
    handle_pose.orientation =
        grasp_orientation;

    const tf2::Vector3 probe_direction =
        tf2::quatRotate(
            grasp_quaternion,
            tf2::Vector3(0.0, 0.0, 1.0));

    geometry_msgs::msg::Pose grasp_pose =
        handle_pose;
    grasp_pose.position.x +=
        probe_direction.x() * grasp_insertion_depth;
    grasp_pose.position.y +=
        probe_direction.y() * grasp_insertion_depth;
    grasp_pose.position.z +=
        probe_direction.z() * grasp_insertion_depth;

    RCLCPP_INFO(
        node->get_logger(),
        "Takeaway bag origin=(%.3f, %.3f, %.3f), "
        "handle centre=(%.3f, %.3f, %.3f), "
        "inserted TCP target=(%.3f, %.3f, %.3f)",
        bag_x,
        bag_y,
        bag_ground_z,
        handle_pose.position.x,
        handle_pose.position.y,
        handle_pose.position.z,
        grasp_pose.position.x,
        grasp_pose.position.y,
        grasp_pose.position.z);

    geometry_msgs::msg::Pose
        target_pregrasp_pose =
            grasp_pose;

    target_pregrasp_pose.position.x -=
        probe_direction.x() * approach_distance;
    target_pregrasp_pose.position.y -=
        probe_direction.y() * approach_distance;
    target_pregrasp_pose.position.z -=
        probe_direction.z() * approach_distance;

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

    const double grasp_tcp_offset_x =
        grasp_pose.position.x - bag_x;
    const double grasp_tcp_offset_y =
        grasp_pose.position.y - bag_y;
    const double grasp_tcp_offset_z =
        grasp_pose.position.z - bag_ground_z;

    const tf2::Vector3 grasp_tcp_offset(
        grasp_tcp_offset_x,
        grasp_tcp_offset_y,
        grasp_tcp_offset_z);
    const tf2::Vector3 place_tcp_offset =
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

    RCLCPP_INFO(
        node->get_logger(),
        "3. Planning to horizontal rear approach pose "
        "(%.3f, %.3f, %.3f)",
        target_pregrasp_pose.position.x,
        target_pregrasp_pose.position.y,
        target_pregrasp_pose.position.z);

    if (!planAndExecutePose(
            arm,
            node,
            compute_ik_client,
            target_pregrasp_pose,
            "tcp_link"))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to reach approach pose.");
        return finish(1);
    }

    RCLCPP_INFO(
        node->get_logger(),
        "4. Probing horizontally from rear to front");

    if (!moveCartesian(
            arm,
            grasp_pose))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Cartesian approach failed.");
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

        moveit_object_attached = attachTakeawayBagToMoveIt(
                scene,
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

    RCLCPP_INFO(
        node->get_logger(),
        "8. Dynamically lifting vertically %.3f m "
        "to fixed bag-bottom base_link Z=%.3f at velocity scale=%.3f, "
        "acceleration scale=%.3f, pitch %.3f -> %.3f rad",
        direct_lift_distance,
        direct_lift_target_bag_ground_z,
        lift_velocity_scaling_factor,
        lift_acceleration_scaling_factor,
        grasp_pitch,
        grasp_pitch + lift_pitch_offset);

    bool lift_completed = direct_lift_distance <= 1.0e-6;
    if (!lift_completed)
    {
        lift_completed = moveCartesian(
            arm,
            lift_pose,
            0.95,
            lift_velocity_scaling_factor,
            lift_acceleration_scaling_factor);
    }

    if (!lift_completed)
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
        RCLCPP_ERROR(
            node->get_logger(),
            "Lift motion failed.");

        force_manager.stopEffort();
        force_manager.switchToPositionControl();

        return finish(1);
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Object hold test for %.1f seconds",
        hold_after_lift_seconds);

    std::this_thread::sleep_for(
        std::chrono::duration<double>(
            hold_after_lift_seconds));

    if (!place_after_pick && return_to_grasp_before_release)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "9. Pick-only stage: lowering the bag back to the grasp "
            "height before release");
        bool lowered_to_grasp = moveCartesian(
            arm,
            grasp_pose,
            0.95,
            lift_velocity_scaling_factor,
            lift_acceleration_scaling_factor);
        if (!lowered_to_grasp)
        {
            RCLCPP_WARN(
                node->get_logger(),
                "Cartesian lowering was incomplete. Falling back to a "
                "collision-aware IK joint goal for the grasp pose.");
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
            "Reducing carry motion scaling: velocity=%.2f, "
            "acceleration=%.3f",
            carry_velocity_scaling_factor,
            carry_acceleration_scaling_factor);
        arm.setMaxVelocityScalingFactor(
            carry_velocity_scaling_factor);
        arm.setMaxAccelerationScalingFactor(
            carry_acceleration_scaling_factor);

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

        if (use_preset_place_joints)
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
                    carry_velocity_scaling_factor,
                    carry_acceleration_scaling_factor))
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

        if (use_preset_place_joints)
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
                    carry_velocity_scaling_factor,
                    carry_acceleration_scaling_factor))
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
            "Holding the release pose for %.2f seconds before detaching",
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

    RCLCPP_INFO(
        node->get_logger(),
        "12. Releasing effort and restoring "
        "position controllers");

    force_manager.stopEffort(true);

    if (!force_manager.switchToPositionControl(true))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to restore position control.");
        return finish(1);
    }

    std::this_thread::sleep_for(300ms);

    if (!setGripperPosition(
            gripper,
            gripper_open,
            gripper_open_velocity_scale,
            gripper_acceleration_scale))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to reopen gripper.");
        return finish(1);
    }

    if (moveit_object_attached)
    {
        arm.detachObject("takeaway_bag");
        scene.removeCollisionObjects(
            {"takeaway_bag"});
    }

    std::this_thread::sleep_for(500ms);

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
        place_retreat_direction.setZ(0.0);

        if (place_retreat_direction.length2() < 1.0e-8)
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "The TCP front-to-back axis has no horizontal component; "
                "post-place retreat is unsafe.");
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

        RCLCPP_INFO(
            node->get_logger(),
            "13. Retracting gripper from front to back %.3f m in %d "
            "horizontal segments after release "
            "(world direction=(%.3f, %.3f, 0.000))",
            place_retreat_distance,
            place_retreat_steps,
            place_retreat_direction.x(),
            place_retreat_direction.y());

        if (!moveCartesianInSegments(
                arm,
                place_retreat_start_pose,
                place_retreat_pose,
                place_retreat_steps,
                "Post-place front-to-back retreat",
                arm_velocity_scaling_factor,
                arm_acceleration_scaling_factor))
        {
            RCLCPP_ERROR(
                node->get_logger(),
                "Post-place front-to-back retreat failed; "
                "not attempting homing.");
            return finish(1);
        }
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
