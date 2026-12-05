// topic_throttle: SIMULATION ONLY. Republishes each "in:out:max_hz" route at most max_hz (wall clock), any message type
// (generic subscription: the type is discovered from the graph). Subscriptions are best effort (compatible with every publisher);
// the outputs are reliable depth 10 (compatible with best-effort and reliable subscribers, incl. the /clock time source).
//   ros2 run greenhouse_sim_relay topic_throttle --ros-args -p routes:="['/clock:/clock_py:250.0', '/joint_states:/joint_states_py:100.0']"
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "throttle_core.hpp"

using greenhouse_sim_relay::RateGate;
using greenhouse_sim_relay::Route;

class TopicThrottle : public rclcpp::Node
{
public:
  TopicThrottle() : Node("topic_throttle")
  {
    // this node itself runs on the WALL clock: it must not depend on the /clock it relays
    const auto list = declare_parameter<std::vector<std::string>>("routes", std::vector<std::string>{});
    if (list.empty()) {throw std::runtime_error("parameter routes is empty");}
    for (const auto & s : list) {routes_.push_back(greenhouse_sim_relay::parseRoute(s));}
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {connect();});
    RCLCPP_INFO(get_logger(), "SIM RELAY: %zu routes (Python nodes only; C++ nodes keep the full-rate topics)", routes_.size());
  }

private:
  struct Live
  {
    rclcpp::GenericSubscription::SharedPtr sub;
    rclcpp::GenericPublisher::SharedPtr pub;
    std::unique_ptr<RateGate> gate;
    uint64_t n_in = 0, n_out = 0;
  };

  void connect()
  {
    const auto types = get_topic_names_and_types();
    for (const auto & r : routes_) {
      if (live_.count(r.in)) {continue;}
      auto it = types.find(r.in);
      if (it == types.end() || it->second.empty()) {continue;}        // publisher not up yet: retry on the next timer
      const std::string type = it->second.front();
      auto & L = live_[r.in];
      L.gate = std::make_unique<RateGate>(r.max_hz);
      L.pub = create_generic_publisher(r.out, type, rclcpp::QoS(10).reliable());
      auto * lp = &L;
      L.sub = create_generic_subscription(r.in, type, rclcpp::QoS(10).best_effort(),
          [this, lp](std::shared_ptr<rclcpp::SerializedMessage> m) {
            ++lp->n_in;
            const double t = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            if (lp->gate->pass(t)) {++lp->n_out; lp->pub->publish(*m);}
          });
      RCLCPP_INFO(get_logger(), "SIM RELAY %s -> %s (%s) at most %.0f Hz", r.in.c_str(), r.out.c_str(), type.c_str(), r.max_hz);
    }
  }

  std::vector<Route> routes_;
  std::map<std::string, Live> live_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TopicThrottle>());
  rclcpp::shutdown();
  return 0;
}
