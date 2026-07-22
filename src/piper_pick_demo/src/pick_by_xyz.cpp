#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <controller_manager_msgs/srv/switch_controller.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

using MoveGroupInterface =
    moveit::planning_interface::MoveGroupInterface;

static bool planAndExecuteNamedTarget(
    MoveGroupInterface& group,
    const std::string& target_name)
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

static bool planAndExecutePose(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& target,
    const std::string& target_link)
{
    group.stop();
    group.clearPoseTargets();
    group.setStartStateToCurrentState();
    group.setPoseTarget(target, target_link);

    MoveGroupInterface::Plan plan;

    if (group.plan(plan) !=
        moveit::core::MoveItErrorCode::SUCCESS)
    {
        group.clearPoseTargets();
        return false;
    }

    const bool executed =
        group.execute(plan) ==
        moveit::core::MoveItErrorCode::SUCCESS;

    group.stop();
    group.clearPoseTargets();
    return executed;
}

static bool moveCartesian(
    MoveGroupInterface& group,
    const geometry_msgs::msg::Pose& target,
    double minimum_fraction = 0.95)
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

    const bool executed =
        group.execute(trajectory) ==
        moveit::core::MoveItErrorCode::SUCCESS;

    group.stop();
    return executed;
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
        const rclcpp::Node::SharedPtr& node)
        : node_(node)
    {
        switch_client_ =
            node_->create_client<SwitchController>(
                "/controller_manager/switch_controller");

        effort_publisher_ =
            node_->create_publisher<
                std_msgs::msg::Float64MultiArray>(
                "/gripper_effort_controller/commands",
                10);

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

    bool switchToPositionControl()
    {
        stopEffort();
        std::this_thread::sleep_for(100ms);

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
                0.0,
                10.0);

        grasp_force_.store(limited_force);
        effort_enabled_.store(true);

        publishEffort(limited_force);
    }

    void stopEffort()
    {
        effort_enabled_.store(false);

        std_msgs::msg::Float64MultiArray command;
        command.data = {0.0, 0.0};

        effort_publisher_->publish(command);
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

    rclcpp::Client<
        SwitchController>::SharedPtr
            switch_client_;

    rclcpp::Publisher<
        std_msgs::msg::Float64MultiArray>::SharedPtr
            effort_publisher_;

    rclcpp::TimerBase::SharedPtr
        effort_timer_;

    std::atomic<bool>
        effort_enabled_{false};

    std::atomic<double>
        grasp_force_{0.0};
};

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

    const double bag_x =
        node->declare_parameter<double>(
            "bag_x",
            0.32);

    const double bag_y =
        node->declare_parameter<double>(
            "bag_y",
            0.0);

    const double bag_ground_z =
        node->declare_parameter<double>(
            "bag_ground_z",
            0.0);

    const double bag_yaw =
        node->declare_parameter<double>(
            "bag_yaw",
            1.57079632679);

    const double bag_length =
        node->declare_parameter<double>(
            "bag_length",
            0.25);

    const double bag_depth =
        node->declare_parameter<double>(
            "bag_depth",
            0.15);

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

    const double wrist_roll =
        node->declare_parameter<double>(
            "wrist_roll",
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
     * 第一次测试只抬升3 cm，避免此前15 cm笛卡尔路径不完整。
     */
    const double lift_height =
        node->declare_parameter<double>(
            "lift_height",
            0.03);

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
            4.0);

    const double contact_wait_seconds =
        node->declare_parameter<double>(
            "contact_wait_seconds",
            2.0);

    const double hold_after_lift_seconds =
        node->declare_parameter<double>(
            "hold_after_lift_seconds",
            3.0);

    /*
     * 先设为false，避免错误的MoveIt附着碰撞体阻止抬升。
     * Gazebo物理夹持成功后再改为true测试。
     */
    const bool attach_moveit_object =
        node->declare_parameter<bool>(
            "attach_moveit_object",
            false);

    if (bag_length <= 0.0 || bag_depth <= 0.0 || bag_height <= 0.0 ||
        handle_outer_width <= 0.0 || handle_diameter <= 0.0 ||
        handle_mount_overlap < 0.0 ||
        handle_mount_overlap >= handle_diameter / 2.0)
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Bag and handle dimensions must be positive, and "
            "handle_mount_overlap must be smaller than the handle radius.");
        rclcpp::shutdown();
        return 1;
    }

    /*
     * 在 executor 开始 spin 前创建 client、publisher 和 timer，
     * 避免运行中动态修改 node 的可执行实体。
     */
    GripperForceManager force_manager(node);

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
            force_manager.stopEffort();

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
        {"takeaway_bag"});

    std::this_thread::sleep_for(500ms);

    arm.setPoseReferenceFrame("base_link");
    arm.setEndEffectorLink("tcp_link");
    arm.setPlanningTime(10.0);
    arm.setNumPlanningAttempts(20);
    arm.setMaxVelocityScalingFactor(0.5);
    arm.setMaxAccelerationScalingFactor(0.03);
    arm.setGoalPositionTolerance(0.01);
    arm.setGoalOrientationTolerance(0.10);

    gripper.setPlanningTime(5.0);

    RCLCPP_INFO(
        node->get_logger(),
        "1. Moving arm to named target '%s'",
        pregrasp_named_target.c_str());

    if (!planAndExecuteNamedTarget(
            arm,
            pregrasp_named_target))
    {
        return finish(1);
    }

    std::this_thread::sleep_for(200ms);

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
    tf2::Quaternion grasp_quaternion =
        horizontal_orientation * wrist_rotation;
    grasp_quaternion.normalize();
    const auto grasp_orientation =
        tf2::toMsg(grasp_quaternion);

    RCLCPP_INFO(
        node->get_logger(),
        "Named pregrasp TCP: "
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
        "Using horizontal handle-grasp pitch %.3f rad and "
        "joint6/TCP roll %.3f rad "
        "(orientation=%.4f, %.4f, %.4f, %.4f)",
        grasp_pitch,
        wrist_roll,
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

    lift_pose.position.z +=
        lift_height;

    RCLCPP_INFO(
        node->get_logger(),
        "3. Planning to horizontal rear approach pose "
        "(%.3f, %.3f, %.3f)",
        target_pregrasp_pose.position.x,
        target_pregrasp_pose.position.y,
        target_pregrasp_pose.position.z);

    if (!planAndExecutePose(
            arm,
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

    if (attach_moveit_object)
    {
        RCLCPP_INFO(
            node->get_logger(),
            "7. Attaching virtual takeaway bag in MoveIt");

        if (!attachTakeawayBagToMoveIt(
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
                handle_mount_overlap))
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
        "8. Lifting vertically %.3f m",
        lift_height);

    if (!moveCartesian(
            arm,
            lift_pose))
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

    RCLCPP_INFO(
        node->get_logger(),
        "9. Releasing effort and restoring "
        "position controllers");

    force_manager.stopEffort();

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
            gripper_open,
            gripper_open_velocity_scale,
            gripper_acceleration_scale))
    {
        RCLCPP_ERROR(
            node->get_logger(),
            "Failed to reopen gripper.");
        return finish(1);
    }

    if (attach_moveit_object)
    {
        arm.detachObject("takeaway_bag");
        scene.removeCollisionObjects(
            {"takeaway_bag"});
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Pick force-control test completed.");

    return finish(0);
}
