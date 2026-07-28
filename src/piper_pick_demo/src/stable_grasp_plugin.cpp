#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace piper_pick_demo
{

class StableGraspPlugin : public gazebo::ModelPlugin
{
public:
    ~StableGraspPlugin() override
    {
        detach();
    }

    void Load(
        gazebo::physics::ModelPtr model,
        sdf::ElementPtr sdf) override
    {
        model_ = std::move(model);
        world_ = model_->GetWorld();

        if (sdf->HasElement("parent_model"))
        {
            parent_model_name_ =
                sdf->Get<std::string>("parent_model");
        }
        if (sdf->HasElement("parent_link"))
        {
            parent_link_name_ =
                sdf->Get<std::string>("parent_link");
        }
        if (sdf->HasElement("child_link"))
        {
            child_link_name_ =
                sdf->Get<std::string>("child_link");
        }
        if (sdf->HasElement("max_attach_distance"))
        {
            max_attach_distance_ =
                sdf->Get<double>("max_attach_distance");
        }

        ros_node_ = gazebo_ros::Node::Get(
            sdf,
            "takeaway_bag_grasp_lock");

        if (!ros_node_)
        {
            gzerr << "StableGraspPlugin could not create its ROS node.\n";
            return;
        }

        service_ = ros_node_->create_service<std_srvs::srv::SetBool>(
            "set_attached",
            std::bind(
                &StableGraspPlugin::onSetAttached,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

        update_connection_ =
            gazebo::event::Events::ConnectWorldUpdateBegin(
                std::bind(&StableGraspPlugin::onUpdate, this));

        RCLCPP_INFO(
            ros_node_->get_logger(),
            "Stable grasp service ready: parent=%s::%s, child=%s::%s",
            parent_model_name_.c_str(),
            parent_link_name_.c_str(),
            model_->GetName().c_str(),
            child_link_name_.c_str());
    }

private:
    using SetBool = std_srvs::srv::SetBool;

    void onSetAttached(
        const std::shared_ptr<SetBool::Request> request,
        std::shared_ptr<SetBool::Response> response)
    {
        std::unique_lock<std::mutex> lock(request_mutex_);

        if (request_pending_)
        {
            response->success = false;
            response->message = "A grasp-lock request is already pending.";
            return;
        }

        requested_attached_ = request->data;
        request_pending_ = true;
        request_complete_ = false;

        if (!request_condition_.wait_for(
                lock,
                std::chrono::seconds(2),
                [this]() { return request_complete_; }))
        {
            request_pending_ = false;
            response->success = false;
            response->message =
                "Gazebo did not process the grasp-lock request in time.";
            return;
        }

        response->success = request_success_;
        response->message = request_message_;
        request_complete_ = false;
    }

    void onUpdate()
    {
        bool requested_attached = false;
        {
            std::lock_guard<std::mutex> lock(request_mutex_);
            if (!request_pending_)
            {
                return;
            }
            requested_attached = requested_attached_;
            request_pending_ = false;
        }

        std::string message;
        const bool success = requested_attached
            ? attach(message)
            : detach(message);

        {
            std::lock_guard<std::mutex> lock(request_mutex_);
            request_success_ = success;
            request_message_ = std::move(message);
            request_complete_ = true;
        }
        request_condition_.notify_all();
    }

    bool attach(std::string& message)
    {
        if (fixed_joint_)
        {
            message = "The takeaway bag is already attached.";
            return true;
        }

        const auto parent_model =
            world_->ModelByName(parent_model_name_);
        const auto child_link =
            model_->GetLink(child_link_name_);
        const auto parent_link = parent_model
            ? parent_model->GetLink(parent_link_name_)
            : gazebo::physics::LinkPtr();

        if (!parent_model || !parent_link || !child_link)
        {
            message = "The configured grasp-lock links do not exist.";
            return false;
        }

        const double distance =
            parent_link->WorldPose().Pos().Distance(
                child_link->WorldPose().Pos());

        if (distance > max_attach_distance_)
        {
            message = "The bag is too far from the gripper to attach.";
            return false;
        }

        fixed_joint_ = world_->Physics()->CreateJoint(
            "fixed",
            model_);

        if (!fixed_joint_)
        {
            message = "Gazebo could not create the fixed grasp joint.";
            return false;
        }

        fixed_joint_->SetName("takeaway_bag_grasp_lock_joint");
        fixed_joint_->Load(
            parent_link,
            child_link,
            ignition::math::Pose3d::Zero);
        fixed_joint_->Init();

        message = "Takeaway bag attached for transport.";
        RCLCPP_INFO(
            ros_node_->get_logger(),
            "%s Link distance was %.3f m.",
            message.c_str(),
            distance);
        return true;
    }

    bool detach(std::string& message)
    {
        if (!fixed_joint_)
        {
            message = "The takeaway bag is already detached.";
            return true;
        }

        fixed_joint_->Detach();
        fixed_joint_->Fini();
        fixed_joint_.reset();

        message = "Takeaway bag detached for release.";
        if (ros_node_)
        {
            RCLCPP_INFO(
                ros_node_->get_logger(),
                "%s",
                message.c_str());
        }
        return true;
    }

    void detach()
    {
        std::string ignored_message;
        detach(ignored_message);
    }

    gazebo::physics::ModelPtr model_;
    gazebo::physics::WorldPtr world_;
    gazebo::physics::JointPtr fixed_joint_;
    gazebo::event::ConnectionPtr update_connection_;

    gazebo_ros::Node::SharedPtr ros_node_;
    rclcpp::Service<SetBool>::SharedPtr service_;

    std::string parent_model_name_{"piper"};
    std::string parent_link_name_{"link6"};
    std::string child_link_name_{"bag_link"};
    double max_attach_distance_{0.40};

    std::mutex request_mutex_;
    std::condition_variable request_condition_;
    bool request_pending_{false};
    bool request_complete_{false};
    bool requested_attached_{false};
    bool request_success_{false};
    std::string request_message_;
};

GZ_REGISTER_MODEL_PLUGIN(StableGraspPlugin)

}  // namespace piper_pick_demo
