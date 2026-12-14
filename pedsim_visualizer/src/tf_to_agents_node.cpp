// Republishes agent_<id> tf frames (e.g. people tracks recorded in a bag) as
// pedsim AgentStates on /pedsim_simulator/simulated_agents.

#include <charconv>
#include <cmath>
#include <map>

#include "rclcpp/rclcpp.hpp"
#include <pedsim_msgs/msg/agent_states.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

using namespace std::chrono_literals;

namespace pedsim {

class TfToAgents : public rclcpp::Node {
public:
  TfToAgents() : Node("tf_to_agents_node") {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    agent_timeout_ = declare_parameter("agent_timeout", 2.0);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_agents_ = create_publisher<pedsim_msgs::msg::AgentStates>(
        "/pedsim_simulator/simulated_agents", 10);
    timer_ = create_wall_timer(40ms, [this] { publishAgents(); });
  }

private:
  struct Agent {
    pedsim_msgs::msg::AgentState state;
    double last_update = 0.0; // node clock, when the tf stamp last changed
  };

  void publishAgents() {
    const std::string prefix = "agent_";
    const double now_s = now().seconds();
    pedsim_msgs::msg::AgentStates msg;
    msg.header.frame_id = frame_id_;

    for (const auto &frame : tf_buffer_->getAllFrameNames()) {
      if (frame.rfind(prefix, 0) != 0)
        continue;
      uint64_t id;
      const char *end = frame.data() + frame.size();
      const auto [ptr, ec] =
          std::from_chars(frame.data() + prefix.size(), end, id);
      if (ec != std::errc() || ptr != end)
        continue;

      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = tf_buffer_->lookupTransform(frame_id_, frame, tf2::TimePointZero);
      } catch (const tf2::ExtrapolationException &) {
        continue; // agent just appeared or is long gone
      } catch (const tf2::TransformException &e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", e.what());
        continue;
      }

      Agent &agent = agents_[id];
      auto &state = agent.state;
      if (tf.header.stamp != state.header.stamp) {
        const auto &p = tf.transform.translation;
        const auto &q = tf.transform.rotation;
        const double dt = (rclcpp::Time(tf.header.stamp) -
                           rclcpp::Time(state.header.stamp))
                              .seconds();
        const double speed =
            dt > 0.0 && dt < agent_timeout_
                ? std::hypot(p.x - state.pose.position.x,
                             p.y - state.pose.position.y) /
                      dt
                : 0.0;
        // Velocity along the tracked heading: the finite-difference direction
        // is just noise for people standing still.
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        state.header = tf.header;
        state.id = id;
        state.pose.position.x = p.x;
        state.pose.position.y = p.y;
        state.pose.position.z = p.z;
        state.pose.orientation = q;
        state.twist.linear.x = speed * std::cos(yaw);
        state.twist.linear.y = speed * std::sin(yaw);
        agent.last_update = now_s;
      }
      if (now_s - agent.last_update > agent_timeout_)
        continue;

      msg.header.stamp = state.header.stamp;
      msg.agent_states.push_back(state);
    }
    pub_agents_->publish(msg);
  }

  std::string frame_id_;
  double agent_timeout_;
  std::map<uint64_t, Agent> agents_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<pedsim_msgs::msg::AgentStates>::SharedPtr pub_agents_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace pedsim

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pedsim::TfToAgents>());
  rclcpp::shutdown();
  return 0;
}
