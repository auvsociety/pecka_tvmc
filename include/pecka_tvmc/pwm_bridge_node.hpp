#pragma once
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

#include "pecka_tvmc/thruster_config.hpp"
#include "pecka_tvmc/msg/thrust_vector.hpp"

namespace pecka_tvmc {

class PwmBridgeNode : public rclcpp::Node {
 public:
  explicit PwmBridgeNode(const rclcpp::NodeOptions& options);
  ~PwmBridgeNode() override;

 private:
  void thrustCb(pecka_tvmc::msg::ThrustVector::SharedPtr msg);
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

  rclcpp::QoS cmd_qos_{rclcpp::QoS(50).reliable()};

  rclcpp::Subscription<pecka_tvmc::msg::ThrustVector>::SharedPtr sub_thrust_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr    pub_pwm_;
  rclcpp::TimerBase::SharedPtr                                    timer_wdg_;
};

}  // namespace pecka_tvmc
