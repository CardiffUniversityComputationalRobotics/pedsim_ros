#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/util/system.hh>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <pedsim_msgs/msg/agent_states.hpp>
#include <thread>

namespace gazebo
{
  class ActorPosesPlugin : public WorldPlugin
  {
  public:
    ActorPosesPlugin() : WorldPlugin() {}

    void Load(physics::WorldPtr _world, sdf::ElementPtr _sdf) override
    {
      this->world_ = _world;

      if (!rclcpp::ok())
      {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "ROS not initialized");
        return;
      }

      node_ = std::make_shared<rclcpp::Node>("gazebo_client");
      subscription_ = node_->create_subscription<pedsim_msgs::msg::AgentStates>(
          "/pedsim_simulator/simulated_agents",
          10,
          std::bind(&ActorPosesPlugin::OnRosMsg, this, std::placeholders::_1));

      // Start a thread to process incoming messages
      rosQueueThread = std::thread([this]()
                                   { rclcpp::spin(node_); });
    }

    // Call back function when receive ROS message
    void OnRosMsg(const pedsim_msgs::msg::AgentStates::SharedPtr msg)
    {
      for (unsigned int mdl = 0; mdl < world_->ModelCount(); mdl++)
      {
        physics::ModelPtr tmp_model = world_->ModelByIndex(mdl);
        std::string frame_id = tmp_model->GetName();

        for (auto &agent_state : msg->agent_states)
        {
          if (frame_id == std::to_string(agent_state.id))
          {
            ignition::math::Pose3d gzb_pose;
            gzb_pose.Pos().Set(agent_state.pose.position.x,
                               agent_state.pose.position.y,
                               agent_state.pose.position.z + MODEL_OFFSET);
            gzb_pose.Rot().Set(agent_state.pose.orientation.w,
                               agent_state.pose.orientation.x,
                               agent_state.pose.orientation.y,
                               agent_state.pose.orientation.z);

            try
            {
              tmp_model->SetWorldPose(gzb_pose);
            }
            catch (gazebo::common::Exception &gz_ex)
            {
              RCLCPP_ERROR(node_->get_logger(), "Error setting pose %s - %s", frame_id.c_str(), gz_ex.GetErrorStr().c_str());
            }
          }
        }
      }
    }

  private:
    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Subscription<pedsim_msgs::msg::AgentStates>::SharedPtr subscription_;
    std::thread rosQueueThread;
    physics::WorldPtr world_;
    const float MODEL_OFFSET = 0.5;
  };

  GZ_REGISTER_WORLD_PLUGIN(ActorPosesPlugin)
}