// Republish the Gazebo clock (one message per 2 ms physics step) at a lower rate.
// Every ROS node with use_sim_time subscribes to /clock; at 500 Hz the Python nodes spent
// ~30 % CPU each just on clock callbacks. 100 Hz (10 ms) is ample for timers and TF.
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class ClockThrottle : public rclcpp::Node {
 public:
  ClockThrottle() : Node("clock_throttle", rclcpp::NodeOptions().use_global_arguments(true)) {
    period_ns_ = static_cast<int64_t>(1e9 / declare_parameter("rate", 100.0));
    auto qos = rclcpp::ClockQoS();
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", qos);
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock_gz", qos, [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
          const int64_t t = rclcpp::Time(m->clock).nanoseconds();
          if (t < last_ || t - last_ >= period_ns_) {  // t < last_: simulation was reset
            last_ = t;
            pub_->publish(*m);
          }
        });
  }

 private:
  int64_t period_ns_{10000000}, last_{-1000000000000LL};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ClockThrottle>());
  rclcpp::shutdown();
}
