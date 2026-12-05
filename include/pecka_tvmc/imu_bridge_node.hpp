#pragma once
#include <atomic>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/static_transform_broadcaster.h"

#include "pecka_tvmc/msg/sensor_data.hpp"
#include "pecka_tvmc/msg/current_point.hpp"

namespace pecka_tvmc {

class ImuBridgeNode : public rclcpp::Node {
 public:
  explicit ImuBridgeNode(const rclcpp::NodeOptions& options);

  static float wrapDeg180(float deg) noexcept;
  static void quaternionToEulerDeg(
      double qw, double qx, double qy, double qz,
      float& roll_deg, float& pitch_deg, float& yaw_deg) noexcept;

 private:
  void imuCb(sensor_msgs::msg::Imu::SharedPtr msg);
  void broadcastStaticTf();

  rclcpp::QoS sensor_qos_{rclcpp::QoS(10).best_effort().durability_volatile()};
  rclcpp::QoS cmd_qos_{rclcpp::QoS(50).reliable()};

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr      sub_imu_;
  rclcpp::Publisher<pecka_tvmc::msg::SensorData>::SharedPtr   pub_sd_;
  rclcpp::Publisher<pecka_tvmc::msg::CurrentPoint>::SharedPtr pub_cur_;

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_depth_;
  std::atomic<float> last_depth_{0.0f};
  std::atomic<bool>  has_depth_{false};

  std::unique_ptr<tf2_ros::TransformBroadcaster>       tf_dyn_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_;

  std::string imu_frame_{"imu_link"};
  std::string base_frame_{"base_link"};
  std::string odom_frame_{"odom"};
  double imu_x_{0}, imu_y_{0}, imu_z_{0};
  double imu_roll_{0}, imu_pitch_{0}, imu_yaw_{0};
  bool   auto_feed_{true};
  bool   publish_odom_tf_{true};
};

}  // namespace pecka_tvmc
