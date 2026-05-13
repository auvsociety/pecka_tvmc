#include "pecka_tvmc/pwm_bridge_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cmath>

namespace pecka_tvmc {

PwmBridgeNode::PwmBridgeNode(const rclcpp::NodeOptions& opts)
    : rclcpp::Node("pwm_bridge", opts)
{
  RCLCPP_INFO(get_logger(), "PwmBridgeNode starting…");

  declare_parameter("config_path",
      ament_index_cpp::get_package_share_directory("pecka_tvmc")
      + "/config/config.json");

  config_path_ = get_parameter("config_path").as_string();
  try {
    config_ = loadThrusterConfig(config_path_);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(get_logger(), "Config load failed: %s", e.what());
    throw;
  }

  const size_t n = static_cast<size_t>(config_.spec.number_of_thrusters);
  prev_thrust_.assign(n, 0.0f);

  // Subscribers
  sub_thrust_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "pecka_tvmc/thrust_raw", sensor_qos_,
      [this](std_msgs::msg::Float32MultiArray::SharedPtr m){ thrustCb(m); });

  // Publishers
  pub_pwm_ = create_publisher<std_msgs::msg::Int32MultiArray>(
      "/control/pwm", cmd_qos_);

  pub_pwm_stamped_ = create_publisher<pecka_tvmc::msg::PwmValues>(
      "/pecka_tvmc/pwm_values", sensor_qos_);

  // Send safe state on startup so ESCs initialise at neutral
  publishSafeState();

  RCLCPP_INFO(get_logger(), "PwmBridgeNode ready — publishing to /control/pwm");
}

// ── thrustCb
void PwmBridgeNode::thrustCb(std_msgs::msg::Float32MultiArray::SharedPtr msg) {
  const size_t n = static_cast<size_t>(config_.spec.number_of_thrusters);
  if (msg->data.size() != n) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
        "Thrust size mismatch: got %zu expected %zu", msg->data.size(), n);
    return;
  }

  // Suppress publish if no meaningful change (saves micro-ROS bandwidth)
  bool changed = false;
  for (size_t i = 0; i < n && !changed; ++i)
    changed = std::abs(msg->data[i] - prev_thrust_[i]) > 0.05f;
  if (!changed) return;
  std::copy(msg->data.begin(), msg->data.end(), prev_thrust_.begin());

  std_msgs::msg::Int32MultiArray pwm_msg;
  pwm_msg.data.resize(n);
  pecka_tvmc::msg::PwmValues stamped;
  stamped.header.stamp    = now();
  stamped.header.frame_id = "base_link";
  stamped.values.resize(static_cast<int>(n));

  for (size_t i = 0; i < n; ++i) {
    const int32_t raw = computePwm(i, msg->data[i]) + config_.pwm_offset;
    // [FIX-3] Apply ESC deadband
    const int32_t pwm = applyDeadband(
        raw, config_.pwm_neutral,
        static_cast<int32_t>(config_.spec.deadband_pwm),
        config_.pwm_min, config_.pwm_max);
    pwm_msg.data[i]               = pwm;
    stamped.values[static_cast<int>(i)] = pwm;
  }

  pub_pwm_->publish(pwm_msg);
  pub_pwm_stamped_->publish(stamped);
}

// ── publishSafeState
void PwmBridgeNode::publishSafeState() {
  const size_t n = static_cast<size_t>(config_.spec.number_of_thrusters);
  std_msgs::msg::Int32MultiArray msg;
  msg.data.assign(n, config_.pwm_neutral);
  pub_pwm_->publish(msg);
  RCLCPP_INFO(get_logger(), "Safe state sent: all thrusters at %d µs",
              config_.pwm_neutral);
}

// ── computePwm
int32_t PwmBridgeNode::computePwm(size_t idx, float norm_thrust) const {
  if (idx >= config_.spec.thruster_types.size()) return config_.pwm_neutral;
  const std::string& type = config_.spec.thruster_types[idx];
  auto it = config_.thrust_maps.find(type);
  if (it == config_.thrust_maps.end()) {
    RCLCPP_ERROR_ONCE(get_logger(), "No map for thruster type '%s'", type.c_str());
    return config_.pwm_neutral;
  }
  const PwmThrustMap& map = it->second;

  // Scale normalised thrust (−100…+100) → physical kgf
  // using the physical range from the thrust map and full_thrust
  const float map_max   = std::abs(map.thrust.back());
  const float map_min   = std::abs(map.thrust.front());
  const float phys_max  = std::min(map_max, map_min);
  const float phys_thr  = norm_thrust * phys_max / config_.spec.full_thrust;

  return map.thrustToPwm(phys_thr);
}

}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pecka_tvmc::PwmBridgeNode)
