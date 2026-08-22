#include "pecka_tvmc/imu_bridge_node.hpp"

#include <cmath>
#include <numbers>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "pecka_tvmc/msg/do_f.hpp"

namespace pecka_tvmc {

ImuBridgeNode::ImuBridgeNode(const rclcpp::NodeOptions& opts)
    : rclcpp::Node("imu_bridge", opts)
{
  RCLCPP_INFO(get_logger(), "ImuBridgeNode starting…");

  declare_parameter("imu_frame_id",  "imu_link");
  declare_parameter("base_frame_id", "base_link");
  declare_parameter("imu_topic",     "/imu/data");
  declare_parameter("imu_x",    0.0);
  declare_parameter("imu_y",    0.0);
  declare_parameter("imu_z",    0.0);
  declare_parameter("imu_roll",  0.0);
  declare_parameter("imu_pitch", 0.0);
  declare_parameter("imu_yaw",   0.0);
  declare_parameter("auto_feed_current_point", true);

  imu_frame_  = get_parameter("imu_frame_id").as_string();
  base_frame_ = get_parameter("base_frame_id").as_string();
  imu_x_      = get_parameter("imu_x").as_double();
  imu_y_      = get_parameter("imu_y").as_double();
  imu_z_      = get_parameter("imu_z").as_double();
  imu_roll_   = get_parameter("imu_roll").as_double();
  imu_pitch_  = get_parameter("imu_pitch").as_double();
  imu_yaw_    = get_parameter("imu_yaw").as_double();
  auto_feed_  = get_parameter("auto_feed_current_point").as_bool();

  tf_dyn_    = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  tf_static_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

  const std::string imu_topic = get_parameter("imu_topic").as_string();

  sub_depth_ = create_subscription<std_msgs::msg::Float32>(
    "/sensors/depth", sensor_qos_,
    [this](std_msgs::msg::Float32::SharedPtr m){ last_depth_ = m->data; });

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, sensor_qos_,
      [this](sensor_msgs::msg::Imu::SharedPtr m){ imuCb(m); });

  pub_sd_  = create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", sensor_qos_);
  pub_cur_ = create_publisher<pecka_tvmc::msg::CurrentPoint>(
      "pecka_tvmc/control/current_point", cmd_qos_);

  broadcastStaticTf();
  RCLCPP_INFO(get_logger(), "ImuBridgeNode ready — topic %s", imu_topic.c_str());
}

// ── imuCb
void ImuBridgeNode::imuCb(sensor_msgs::msg::Imu::SharedPtr msg) {
  float roll, pitch, yaw;
  quaternionToEulerDeg(
      msg->orientation.w, msg->orientation.x,
      msg->orientation.y, msg->orientation.z,
      roll, pitch, yaw);

  // Apply mounting rotation offsets (degrees)
  roll  += static_cast<float>(imu_roll_);
  pitch += static_cast<float>(imu_pitch_);
  yaw   += static_cast<float>(imu_yaw_);

  // Wrap yaw to (−180, +180]
  yaw = std::fmod(yaw + 180.0f, 360.0f) - 180.0f;

  // Publish SensorData
  pecka_tvmc::msg::SensorData sd;
  sd.header     = msg->header;
  sd.yaw        = yaw;
  sd.pitch      = pitch;
  sd.roll       = roll;
  sd.depth      = last_depth_;
  sd.depth_rate = 0.0f;
  pub_sd_->publish(sd);

  // Auto-feed angular current_point to MotionControllerNode PIDs
  if (auto_feed_) {
    auto send = [&](uint8_t dof, float val) {
      pecka_tvmc::msg::CurrentPoint cp;
      cp.dof     = dof;
      cp.current = val;
      pub_cur_->publish(cp);
    };
    send(pecka_tvmc::msg::DoF::ROLL,  roll);
    send(pecka_tvmc::msg::DoF::PITCH, pitch);
    send(pecka_tvmc::msg::DoF::YAW,   yaw);
  }

  // Dynamic TF: shows current vehicle orientation in RViz
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp    = msg->header.stamp;
  tf.header.frame_id = base_frame_;
  tf.child_frame_id  = imu_frame_;
  tf.transform.translation.x = imu_x_;
  tf.transform.translation.y = imu_y_;
  tf.transform.translation.z = imu_z_;
  tf.transform.rotation      = msg->orientation;
  tf_dyn_->sendTransform(tf);
}

// ── broadcastStaticTf
void ImuBridgeNode::broadcastStaticTf() {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp    = now();
  tf.header.frame_id = base_frame_;
  tf.child_frame_id  = imu_frame_;
  tf.transform.translation.x = imu_x_;
  tf.transform.translation.y = imu_y_;
  tf.transform.translation.z = imu_z_;

  tf2::Quaternion q;
  q.setRPY(
      imu_roll_  * std::numbers::pi / 180.0,
      imu_pitch_ * std::numbers::pi / 180.0,
      imu_yaw_   * std::numbers::pi / 180.0);
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.rotation.w = q.w();
  tf_static_->sendTransform(tf);

  RCLCPP_INFO(get_logger(),
      "Static TF: %s→%s  xyz=(%.3f,%.3f,%.3f) rpy=(%.1f°,%.1f°,%.1f°)",
      base_frame_.c_str(), imu_frame_.c_str(),
      imu_x_, imu_y_, imu_z_, imu_roll_, imu_pitch_, imu_yaw_);
}

// ── quaternionToEulerDeg
// ZYX (aerospace) intrinsic rotation → Roll, Pitch, Yaw in degrees, NED.
void ImuBridgeNode::quaternionToEulerDeg(
    double qw, double qx, double qy, double qz,
    float& roll_deg, float& pitch_deg, float& yaw_deg) noexcept
{
  constexpr double R2D = 180.0 / std::numbers::pi;

  // Roll (X-axis rotation)
  roll_deg  = static_cast<float>(
      std::atan2(2.0*(qw*qx + qy*qz), 1.0 - 2.0*(qx*qx + qy*qy)) * R2D);

  // Pitch (Y-axis rotation) — clamped for numerical safety
  pitch_deg = static_cast<float>(
      std::asin(std::clamp(2.0*(qw*qy - qz*qx), -1.0, 1.0)) * R2D);

  // Yaw (Z-axis rotation)
  yaw_deg   = static_cast<float>(
      std::atan2(2.0*(qw*qz + qx*qy), 1.0 - 2.0*(qy*qy + qz*qz)) * R2D);
}

}

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pecka_tvmc::ImuBridgeNode)
