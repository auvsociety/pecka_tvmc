#pragma once
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

#include "pecka_tvmc/thruster_config.hpp"
#include "pecka_tvmc/msg/pwm_values.hpp"

namespace pecka_tvmc {

class PwmBridgeNode : public rclcpp::Node {
 public:
  explicit PwmBridgeNode(const rclcpp::NodeOptions& options);
  ~PwmBridgeNode() override;

 private:
  void thrustCb(std_msgs::msg::Float32MultiArray::SharedPtr msg);
  void watchdogCb();
  void publishSafeState();
  [[nodiscard]] int32_t computePwm(size_t idx, float normalised_thrust) const;

  ThrusterConfig config_;
  std::string    config_path_;
  std::vector<float> prev_thrust_;
  rclcpp::Time       last_thrust_t_;
  rclcpp::Time       last_pub_t_;
  double             thrust_timeout_s_{0.5};
  double             pwm_keepalive_s_{0.15};

  rclcpp::QoS sensor_qos_{rclcpp::QoS(10).best_effort().durability_volatile()};
  rclcpp::QoS cmd_qos_{rclcpp::QoS(50).reliable()};

  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_thrust_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr      pub_pwm_;
  rclcpp::Publisher<pecka_tvmc::msg::PwmValues>::SharedPtr          pub_pwm_stamped_;
  rclcpp::TimerBase::SharedPtr                                      timer_wdg_;
};

}  // namespace pecka_tvmc
