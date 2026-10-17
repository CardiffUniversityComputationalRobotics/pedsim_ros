
#ifndef GAZEBO_PLUGINS_ACTORPOSEPLUGIN_HH_
#define GAZEBO_PLUGINS_ACTORPOSEPLUGIN_HH_

// The only required include in the header is this one.
// All others will depend on what your plugin does.
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>

#include <gz/sim/Actor.hh>
#include <gz/common/Animation.hh>


#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/math/Pose3.hh>
#include <gz/msgs/entity_factory_v.pb.h>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/components/Actor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <chrono>
#include <cmath>
#include <iostream>
#include <unordered_map>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <gz/plugin/Register.hh>
#include <random>


#include "rclcpp/rclcpp.hpp"
#include <std_msgs/msg/string.hpp>
#include <pedsim_msgs/msg/agent_states.hpp>
#include <thread>

namespace PedsimGazeboPlugin
{
  class ActorPosesPlugin:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
  {

    /// \brief Constructor
    public: ActorPosesPlugin();
    public: ~ActorPosesPlugin();

    // GZ_SIM Stuff
    public: void Configure(
    
                const gz::sim::Entity &_entity,
                const std::shared_ptr<const sdf::Element> &_sdf,
                gz::sim::EntityComponentManager &_ecm,
                gz::sim::EventManager &_eventManager) override;

    public: void PreUpdate(const gz::sim::UpdateInfo &_info,
                gz::sim::EntityComponentManager &_ecm) override;
    
    // ROS2 Stuff
    private: std::shared_ptr<rclcpp::Node> ros_node_;
    private: rclcpp::Subscription<pedsim_msgs::msg::AgentStates>::SharedPtr agents_subscriber_;
    private: std::shared_ptr<std::thread> ros_spin_thread_;
    private: void OnRosMsg(const pedsim_msgs::msg::AgentStates::SharedPtr msg);

    // Mutex for thread safety
    private: std::mutex pose_mutex_;

    private: pedsim_msgs::msg::AgentStates::SharedPtr pedsim_agents_info;

    // Actor name -> entity, rebuilt every PreUpdate from the actor entities
    private: std::unordered_map<std::string, gz::sim::Entity> actor_entities_;

    // Move actors
    private: void SetActorPose(gz::sim::EntityComponentManager &ecm,
                              const std::string &actorName,
                              const gz::math::Pose3d &newPose);
  };
}
#endif

