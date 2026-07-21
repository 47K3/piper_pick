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
            rclcpp::get_logger("pick_by_xyz"),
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
            rclcpp::get_logger("pick_by_xyz"),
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
        rclcpp::get_logger("pick_by_xyz"),
        "Cartesian path achieved %.1f%%, error code=%d",
        fraction * 100.0,
        error_code.val);

    if (fraction < minimum_fraction)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("pick_by_xyz"),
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
            rclcpp::get_logger("pick_by_xyz"),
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

static bool attachCubeToMoveIt(
    moveit::planning_interface::PlanningSceneInterface& scene,
    double cube_x,
    double cube_y,
    double cube_z)
{
    moveit_msgs::msg::AttachedCollisionObject attached;

    attached.link_name = "tcp_link";
    attached.object.header.frame_id = "base_link";
    attached.object.id = "pick_cube";

    shape_msgs::msg::SolidPrimitive cube;
    cube.type = shape_msgs::msg::SolidPrimitive::BOX;
    cube.dimensions = {0.04, 0.04, 0.04};

    geometry_msgs::msg::Pose cube_pose;
    cube_pose.position.x = cube_x;
    cube_pose.position.y = cube_y;
    cube_pose.position.z = cube_z;
    cube_pose.orientation.w = 1.0;

    attached.object.primitives.push_back(cube);
    attached.object.primitive_poses.push_back(cube_pose);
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
            "pick_by_xyz");

    if (!node->has_parameter("use_sim_time"))
    {
        node->declare_parameter<bool>(
            "use_sim_time",
            true);
    }

    const std::string pregrasp_named_target =
        node->declare_parameter<std::string>(
            "pregrasp_named_target",
            "pregrasp");

    const double x =
        node->declare_parameter<double>(
            "x",
            0.30);

    const double y =
        node->declare_parameter<double>(
            "y",
            0.0);

    const double z =
        node->declare_parameter<double>(
            "z",
            0.021);

    const double grasp_offset_z =
        node->declare_parameter<double>(
            "grasp_offset_z",
            0.0);

    const double approach_height =
        node->declare_parameter<double>(
            "approach_height",
            0.10);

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
            1.0);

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

    arm.detachObject("pick_cube");
    scene.removeCollisionObjects(
        {"pick_cube"});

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

    const auto grasp_orientation =
        tf2::toMsg(pregrasp_quaternion);

    RCLCPP_INFO(
        node->get_logger(),
        "Named pregrasp TCP: "
        "position=(%.3f, %.3f, %.3f), "
        "orientation=(%.4f, %.4f, %.4f, %.4f)",
        named_pregrasp_pose.position.x,
        named_pregrasp_pose.position.y,
        named_pregrasp_pose.position.z,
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

    geometry_msgs::msg::Pose grasp_pose;
    grasp_pose.position.x = x;
    grasp_pose.position.y = y;
    grasp_pose.position.z =
        z + grasp_offset_z;
    grasp_pose.orientation =
        grasp_orientation;

    geometry_msgs::msg::Pose
        target_pregrasp_pose =
            grasp_pose;

    target_pregrasp_pose.position.z +=
        approach_height;

    geometry_msgs::msg::Pose lift_pose =
        grasp_pose;

    lift_pose.position.z +=
        lift_height;

    RCLCPP_INFO(
        node->get_logger(),
        "3. Moving to approach pose "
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
        "4. Moving straight down");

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
            "7. Attaching virtual cube in MoveIt");

        if (!attachCubeToMoveIt(
                scene,
                x,
                y,
                z))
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
        arm.detachObject("pick_cube");
        scene.removeCollisionObjects(
            {"pick_cube"});
    }

    RCLCPP_INFO(
        node->get_logger(),
        "Pick force-control test completed.");

    return finish(0);
}