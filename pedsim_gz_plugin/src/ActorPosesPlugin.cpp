// Include necessary headers
#include <string>
#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <rclcpp/rclcpp.hpp>

#include "pedsim_gz_plugin/ActorPosesPlugin.h"

// Register the plugin with Gazebo Sim
GZ_ADD_PLUGIN(
    PedsimGazeboPlugin::ActorPosesPlugin,
    gz::sim::System,
    PedsimGazeboPlugin::ActorPosesPlugin::ISystemConfigure,
    PedsimGazeboPlugin::ActorPosesPlugin::ISystemPreUpdate)

using namespace std::chrono_literals;

namespace PedsimGazeboPlugin
{

    ActorPosesPlugin::ActorPosesPlugin()
    {
    }

    ActorPosesPlugin::~ActorPosesPlugin()
    {
        // Shutdown ROS2
        if (ros_node_ && rclcpp::ok())
        {
            rclcpp::shutdown();
        }
        if (ros_spin_thread_ && ros_spin_thread_->joinable())
        {
            ros_spin_thread_->join();
        }
    }

    void ActorPosesPlugin::Configure(const gz::sim::Entity &_entity,
                                     const std::shared_ptr<const sdf::Element> &sdf,
                                     gz::sim::EntityComponentManager &_ecm,
                                     gz::sim::EventManager &_eventManager)
    {
        // Initialize ROS2
        if (!rclcpp::ok())
        {
            rclcpp::init(0, nullptr);
        }

        // Create ROS2 node
        ros_node_ = std::make_shared<rclcpp::Node>("actor_pose_plugin_node");

        // Create subscriber
        agents_subscriber_ = ros_node_->create_subscription<pedsim_msgs::msg::AgentStates>(
            "/pedsim_simulator/simulated_agents",
            10,
            std::bind(&ActorPosesPlugin::OnRosMsg, this, std::placeholders::_1));

        // Start ROS2 spinning in a separate thread
        ros_spin_thread_ = std::make_shared<std::thread>([this]()
                                                         { rclcpp::spin(ros_node_); });
    }

    void ActorPosesPlugin::PreUpdate(const gz::sim::UpdateInfo &_info,
                                     gz::sim::EntityComponentManager &_ecm)
    {
        if (_info.paused)
        {
            return;
        }

        pedsim_msgs::msg::AgentStates::SharedPtr agents_info;
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            agents_info = pedsim_agents_info;
        }

        if (!agents_info)
        {
            return;
        }

        // EntityByComponents(Name) scanned every named entity in the
        // world per agent per physics step (~1.35 ms/step in office.world);
        // index only the actors, rebuilt each step so spawns/removals are seen.
        actor_entities_.clear();
        _ecm.Each<gz::sim::components::Actor, gz::sim::components::Name>(
            [&](const gz::sim::Entity &_entity,
                const gz::sim::components::Actor *,
                const gz::sim::components::Name *_name) -> bool
            {
                actor_entities_[_name->Data()] = _entity;
                return true;
            });

        for (const auto &agent_state : agents_info->agent_states)
        {
            std::string agentName = "agent_" + std::to_string(agent_state.id);

            gz::math::Pose3d newPose;

            gz::math::Quaterniond quatNewPose(agent_state.pose.orientation.w,
                                              agent_state.pose.orientation.x,
                                              agent_state.pose.orientation.y,
                                              agent_state.pose.orientation.z);
            quatNewPose.Normalize();
            gz::math::Vector3d eulerNewPose = quatNewPose.Euler();

            newPose.Set(agent_state.pose.position.x,
                        agent_state.pose.position.y,
                        agent_state.pose.position.z,
                        eulerNewPose.X(),
                        eulerNewPose.Y(),
                        eulerNewPose.Z());

            // Instantiate SetTrajectoryPose to set the new trajectory
            SetActorPose(_ecm, agentName, newPose);
        }
    }

    void ActorPosesPlugin::OnRosMsg(const pedsim_msgs::msg::AgentStates::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        pedsim_agents_info = msg;
    }

    void ActorPosesPlugin::SetActorPose(gz::sim::EntityComponentManager &ecm,
                                        const std::string &actorName,
                                        const gz::math::Pose3d &newPose)
    {
        auto it = actor_entities_.find(actorName);
        if (it == actor_entities_.end())
        {
            return;
        }
        gz::sim::Entity actorEntity = it->second;

        // Check if the actor already has a Pose component
        auto poseComp = ecm.Component<gz::sim::components::Pose>(actorEntity);
        if (poseComp)
        {
            // Update the existing pose
            poseComp->Data() = newPose;
        }
        else
        {
            // Create a new Pose component if it doesn't exist
            ecm.CreateComponent(actorEntity, gz::sim::components::Pose(newPose));
        }

        // Mark the component as changed to ensure the update is processed
        ecm.SetChanged(actorEntity, gz::sim::components::Pose::typeId,
                       gz::sim::ComponentState::OneTimeChange);
    }
} // namespace PedsimGazeboPlugin
