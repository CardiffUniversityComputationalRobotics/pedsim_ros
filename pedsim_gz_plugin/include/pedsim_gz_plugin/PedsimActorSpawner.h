#ifndef GAZEBO_PLUGINS_PEDSIMACTORSPAWNER_HH_
#define GAZEBO_PLUGINS_PEDSIMACTORSPAWNER_HH_

#include <string>
#include <unordered_set>

// Gazebo Sim
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/entity_factory_v.pb.h>
#include <gz/transport/Node.hh>
#include <gz/plugin/Register.hh>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <pedsim_msgs/msg/agent_states.hpp>

// XML
#include <tinyxml2.h>

namespace PedsimGazeboPlugin
{
  class PedsimActorSpawner:
    public rclcpp::Node
  {

    /// \brief Constructor
    public: PedsimActorSpawner();
    public: ~PedsimActorSpawner();

    public: rclcpp::Subscription<pedsim_msgs::msg::AgentStates>::SharedPtr subscription_;

    private: std::shared_ptr<gz::transport::Node> gz_node_;

    private: void actor_poses_callback(const pedsim_msgs::msg::AgentStates::SharedPtr msg);

    private: void spawn_pedsim(pedsim_msgs::msg::AgentStates::SharedPtr agents_);

    private: std::string generate_model_sdf(const std::string &agentName_);

    private: bool spawn_model(const std::string &agentName, const std::string &agentSDF, const gz::msgs::Pose &agentPose);

    private: std::string world_name_;

    private: std::unordered_set<std::string> spawned_agent_names_;

    private: bool shutdown_requested_ = false;
  };
}
#endif
