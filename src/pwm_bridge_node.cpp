#include "pecka_tvmc/pwm_bridge_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace pecka_tvmc {

using namespace std::chrono_literals;

PwmBridgeNode::PwmBridgeNode(const rclcpp::NodeOptions& opts)
    : rclcpp::Node("pwm_bridge", opts)
{
  RCLCPP_INFO(get_logger(), "PwmBridgeNode starting…");

  declare_parameter("config_path",
      ament_index_cpp::get_package_share_directory("pecka_tvmc")
      + "/config/config.json");
  declare_parameter("thrust_timeout_sec", 0.5);
  declare_parameter("pwm_keepalive_sec", 0.15);

  config_path_      = get_parameter("config_path").as_string();
  thrust_timeout_s_ = get_parameter("thrust_timeout_sec").as_double();
  pwm_keepalive_s_  = get_parameter("pwm_keepalive_sec").as_double();
  try {
    config_ = loadThrusterConfig(config_path_);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(get_logger(), "Config load failed: %s", e.what());
    throw;
  }

  const size_t n = static_cast<size_t>(config_.spec.number_of_thrusters);
  prev_thrust_.assign(n, 0.0f);
  last_thrust_t_ = now();
  last_pub_t_    = last_thrust_t_;

  // Subscribers — RELIABLE matches MotionControllerNode::pub_raw_ so zero-thrust never drops
  sub_thrust_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "pecka_tvmc/thrust_raw", cmd_qos_,
      [this](std_msgs::msg::Float32MultiArray::SharedPtr m){ thrustCb(m); });

  // Publishers
  pub_pwm_ = create_publisher<std_msgs::msg::Int32MultiArray>(
      "/control/pwm", cmd_qos_);

  pub_pwm_stamped_ = create_publisher<pecka_tvmc::msg::PwmValues>(
      "/pecka_tvmc/pwm_values", sensor_qos_);

  timer_wdg_ = rclcpp::create_timer(
      this, get_clock(), 100ms, [this]{ watchdogCb(); });

  // Send safe state on startup so ESCs initialise at neutral
  publishSafeState();

  RCLCPP_INFO(get_logger(), "PwmBridgeNode ready — publishing to /control/pwm");
}

PwmBridgeNode::~PwmBridgeNode() {
  if (rclcpp::ok()) {
    publishSafeState();
  }
}

// ── watchdogCb
void PwmBridgeNode::watchdogCb() {
  if (thrust_timeout_s_ <= 0.0 || thrust_timeout_s_ >= 3600.0) return;
  const bool any_nonzero = std::any_of(
      prev_thrust_.begin(), prev_thrust_.end(),
      [](float v) { return std::abs(v) > 1e-4f; });
  if (!any_nonzero) return;

  const double age = (now() - last_thrust_t_).nanoseconds() * 1e-9;
  if (age > thrust_timeout_s_) {
    RCLCPP_WARN(get_logger(), "[WDG] thrust_raw stale (%.2f s) — reverting PWM to neutral", age);
    publishSafeState();
  }
}

// ── thrustCb
void PwmBridgeNode::thrustCb(std_msgs::msg::Float32MultiArray::SharedPtr msg) {
  const size_t n = static_cast<size_t>(config_.spec.number_of_thrusters);
  if (msg->data.size() != n) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
        "Thrust size mismatch: got %zu expected %zu", msg->data.size(), n);
    return;
  }

  for (float v : msg->data) {
    if (!std::isfinite(v)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
          "Non-finite thrust command received — ignoring");
      return;
    }
  }

  last_thrust_t_ = now();

  const bool is_all_zero = std::all_of(
      msg->data.begin(), msg->data.end(),
      [](float v) { return std::abs(v) <= 1e-4f; });
  const bool prev_all_zero = std::all_of(
      prev_thrust_.begin(), prev_thrust_.end(),
      [](float v) { return std::abs(v) <= 1e-4f; });

  // Suppress publish if no meaningful change (saves micro-ROS bandwidth),
  // EXCEPT never suppress a transition from non-zero to all-zero (safe state)
  // or a periodic keepalive while non-zero so the ESP32 watchdog stays fed.
  bool changed = (is_all_zero && !prev_all_zero);
  for (size_t i = 0; i < n && !changed; ++i)
    changed = std::abs(msg->data[i] - prev_thrust_[i]) > 0.05f;
  const double since_pub = (now() - last_pub_t_).nanoseconds() * 1e-9;
  const bool keepalive_due =
      !is_all_zero && (pwm_keepalive_s_ > 0.0) && (since_pub >= pwm_keepalive_s_);
  if (!changed && !keepalive_due) return;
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
    pwm_msg.data[i]                    = pwm;
    stamped.values[static_cast<int>(i)] = pwm;
  }

  pub_pwm_->publish(pwm_msg);
  pub_pwm_stamped_->publish(stamped);
  last_pub_t_ = now();
}

// ── publishSafeState
void PwmBridgeNode::publishSafeState() {
  const size_t n = static_cast<size_t>(config_.spec.number_of_thrusters);
  std::fill(prev_thrust_.begin(), prev_thrust_.end(), 0.0f);

  std_msgs::msg::Int32MultiArray msg;
  msg.data.assign(n, config_.pwm_neutral);
  pub_pwm_->publish(msg);

  pecka_tvmc::msg::PwmValues stamped;
  stamped.header.stamp    = now();
  stamped.header.frame_id = "base_link";
  stamped.values.assign(n, config_.pwm_neutral);
  pub_pwm_stamped_->publish(stamped);
  last_pub_t_ = now();

  RCLCPP_INFO(get_logger(), "Safe state sent: all thrusters at %d µs",
              config_.pwm_neutral);
}

// ── computePwm
int32_t PwmBridgeNode::computePwm(size_t idx, float norm_thrust) const {
  if (idx >= config_.spec.thruster_types.size() || config_.spec.full_thrust <= 0.0f) {
    return config_.pwm_neutral;
  }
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

}  // namespace pecka_tvmc

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pecka_tvmc::PwmBridgeNode)
