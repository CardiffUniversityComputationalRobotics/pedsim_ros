
#include "pedsim_gz_plugin/PedsimActorSpawner.h"

#include <array>
#include <algorithm>
#include <functional>
#include <thread>
#include <vector>

using namespace tinyxml2;

namespace PedsimGazeboPlugin
{
    namespace
    {
        std::string make_file_uri(const std::string &absolute_path)
        {
            return "file://" + absolute_path;
        }
    }

    using std::placeholders::_1;

    PedsimActorSpawner::PedsimActorSpawner()
        : Node("pedsim_actor_spawner")
    {
        world_name_ = this->declare_parameter<std::string>("world_name", "default");
        create_service_wait_timeout_sec_ =
            this->declare_parameter<double>("create_service_wait_timeout_sec", 30.0);
        create_service_wait_poll_ms_ =
            this->declare_parameter<int>("create_service_wait_poll_ms", 250);

        auto qos = rclcpp::SensorDataQoS();
        subscription_ = this->create_subscription<pedsim_msgs::msg::AgentStates>(
            "/pedsim_simulator/simulated_agents", qos,
            std::bind(&PedsimActorSpawner::actor_poses_callback, this, std::placeholders::_1));
    }

    PedsimActorSpawner::~PedsimActorSpawner()
    {
    }

    void PedsimActorSpawner::spawn_pedsim(pedsim_msgs::msg::AgentStates::SharedPtr agents_)
    {
        if (shutdown_requested_)
        {
            return;
        }

        if (!agents_ || agents_->agent_states.empty())
        {
            RCLCPP_DEBUG(this->get_logger(), "Waiting for a non-empty PedSim agent list before spawning actors.");
            return;
        }

        if (!gz_node_)
        {
            gz_node_ = std::make_shared<gz::transport::Node>();
        }

        if (!world_create_service_ready_ && !wait_for_world_create_service())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Gazebo world '%s' is not ready for actor creation yet; delaying spawn until service '%s' is available.",
                world_name_.c_str(),
                world_create_service().c_str());
            return;
        }

        std::size_t spawned_now = 0;

        // Spawn only actors that are still missing so transient failures can be retried.
        for (const auto &dataAgent_ : agents_->agent_states)
        {
            std::string agentName = "agent_" + std::to_string(dataAgent_.id);
            if (spawned_agent_names_.count(agentName) > 0)
            {
                continue;
            }

            std::string agentSDF = generate_model_sdf(agentName);

            gz::msgs::Pose agentPose;
            auto agentPosition = agentPose.mutable_position();
            agentPosition->set_x(dataAgent_.pose.position.x);
            agentPosition->set_y(dataAgent_.pose.position.y);
            agentPosition->set_z(dataAgent_.pose.position.z);

            auto agentOrientation = agentPose.mutable_orientation();
            agentOrientation->set_x(dataAgent_.pose.orientation.x);
            agentOrientation->set_y(dataAgent_.pose.orientation.y);
            agentOrientation->set_z(dataAgent_.pose.orientation.z);
            agentOrientation->set_w(dataAgent_.pose.orientation.w);

            if (spawn_model(agentName, agentSDF, agentPose))
            {
                spawned_agent_names_.insert(agentName);
                ++spawned_now;
            }
        }

        std::size_t missing_agents = 0;
        for (const auto &dataAgent_ : agents_->agent_states)
        {
            std::string agentName = "agent_" + std::to_string(dataAgent_.id);
            if (spawned_agent_names_.count(agentName) == 0)
            {
                ++missing_agents;
            }
        }

        if (missing_agents > 0)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Spawned %zu actors from the latest PedSim update; %zu are still pending and will be retried.",
                spawned_now,
                missing_agents);
            return;
        }

        shutdown_requested_ = true;
        subscription_.reset();

        RCLCPP_INFO(
            this->get_logger(),
            "Spawned all %zu PedSim actors in world '%s'. Shutting down the PedSim actor spawner node.",
            agents_->agent_states.size(),
            world_name_.c_str());

        rclcpp::shutdown();
    }

    std::string PedsimActorSpawner::generate_model_sdf(const std::string &agentName_)
    {
        // Pick a deterministic mesh so agents stay visually stable across runs.
        const std::array<std::string, 5> animation_files = {
            "walk.dae",
            "walk-green.dae",
            "walk-blue.dae",
            "walk-red.dae", "stand.dae"};

        // Get the path to the media folder within the ROS2 package
        std::string package_share_directory = ament_index_cpp::get_package_share_directory("pedsim_gz_plugin");
        std::string models_path = package_share_directory + "/models/";
        // const std::string &mesh_file =
        //     animation_files[std::hash<std::string>{}(agentName_) % animation_files.size()];
        const std::string &mesh_file =
            animation_files[4];
        const std::string mesh_uri = make_file_uri(models_path + mesh_file);

        XMLDocument doc;
        XMLElement *sdfElement = doc.NewElement("sdf");
        sdfElement->SetAttribute("version", "1.6");
        doc.InsertFirstChild(sdfElement);

        // Actor
        XMLElement *actorElement = doc.NewElement("actor");
        actorElement->SetAttribute("name", agentName_.c_str());
        sdfElement->InsertEndChild(actorElement);
        XMLElement *skinElement = doc.NewElement("skin");
        XMLElement *skinFilenameElement = doc.NewElement("filename");
        skinFilenameElement->SetText(mesh_uri.c_str());
        skinElement->InsertEndChild(skinFilenameElement);
        XMLElement *skinScaleElement = doc.NewElement("scale");
        skinScaleElement->SetText("1.0");
        skinElement->InsertEndChild(skinScaleElement);
        actorElement->InsertEndChild(skinElement);

        // Animation 1 - walk
        XMLElement *animationElement1 = doc.NewElement("animation");
        animationElement1->SetAttribute("name", "walk");
        XMLElement *animationFilenameElement1 = doc.NewElement("filename");
        animationFilenameElement1->SetText(mesh_uri.c_str());
        animationElement1->InsertEndChild(animationFilenameElement1);
        XMLElement *interpolateElement1 = doc.NewElement("interpolate_x");
        interpolateElement1->SetText("true");
        animationElement1->InsertEndChild(interpolateElement1);
        actorElement->InsertEndChild(animationElement1);

        XMLPrinter printer;
        doc.Print(&printer);
        return std::string(printer.CStr());
    }

    bool PedsimActorSpawner::wait_for_world_create_service()
    {
        if (world_create_service_available())
        {
            world_create_service_ready_ = true;
            return true;
        }

        const double wait_timeout_sec = std::max(0.0, create_service_wait_timeout_sec_);
        const int poll_ms = std::max(1, create_service_wait_poll_ms_);
        const auto timeout = std::chrono::duration<double>(wait_timeout_sec);
        const auto poll_period = std::chrono::milliseconds(poll_ms);
        const auto start = std::chrono::steady_clock::now();
        const std::string request_service = world_create_service();

        RCLCPP_INFO(
            this->get_logger(),
            "Waiting up to %.1f seconds for Gazebo world create service '%s' before spawning PedSim actors.",
            wait_timeout_sec,
            request_service.c_str());

        while (rclcpp::ok() && std::chrono::steady_clock::now() - start < timeout)
        {
            std::this_thread::sleep_for(poll_period);

            if (world_create_service_available())
            {
                world_create_service_ready_ = true;
                RCLCPP_INFO(
                    this->get_logger(),
                    "Gazebo world create service '%s' is available; spawning PedSim actors.",
                    request_service.c_str());
                return true;
            }
        }

        return false;
    }

    bool PedsimActorSpawner::world_create_service_available() const
    {
        if (!gz_node_)
        {
            return false;
        }

        std::vector<gz::transport::ServicePublisher> publishers;
        return gz_node_->ServiceInfo(world_create_service(), publishers) && !publishers.empty();
    }

    std::string PedsimActorSpawner::world_create_service() const
    {
        return "/world/" + world_name_ + "/create";
    }

    bool PedsimActorSpawner::spawn_model(const std::string &agentName, const std::string &agentSDF, const gz::msgs::Pose &agentPose)
    {
        gz::msgs::EntityFactory req;
        gz::msgs::Boolean res;
        bool result = false;
        unsigned int timeout = 5000; // Timeout in milliseconds

        req.set_sdf(agentSDF);
        req.set_name(agentName);
        req.mutable_pose()->CopyFrom(agentPose);

        const std::string request_service = "/world/" + world_name_ + "/create";
        bool executed = gz_node_->Request(request_service, req, timeout, res, result);

        if (executed && result && res.data())
        {
            RCLCPP_INFO(this->get_logger(), "Successfully spawned %s in Gazebo Sim", agentName.c_str());
            return true;
        }

        RCLCPP_ERROR(
            this->get_logger(),
            "Failed to spawn %s in Gazebo world '%s' (service=%s, executed=%d, result=%d, response=%d)",
            agentName.c_str(),
            world_name_.c_str(),
            request_service.c_str(),
            executed,
            result,
            res.data());
        return false;
    }

    void PedsimActorSpawner::actor_poses_callback(const pedsim_msgs::msg::AgentStates::SharedPtr actors)
    {
        spawn_pedsim(actors);
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PedsimGazeboPlugin::PedsimActorSpawner>();
    rclcpp::spin(node);
    if (rclcpp::ok())
    {
        rclcpp::shutdown();
    }
    return 0;
}
