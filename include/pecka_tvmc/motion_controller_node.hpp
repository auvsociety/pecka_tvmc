#pragma once
#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

#include "pecka_tvmc/pid_controller.hpp"
#include "pecka_tvmc/thruster_config.hpp"

#include "pecka_tvmc/msg/command.hpp"
#include "pecka_tvmc/msg/control_mode.hpp"
#include "pecka_tvmc/msg/current_point.hpp"
#include "pecka_tvmc/msg/do_f.hpp"
#include "pecka_tvmc/msg/pid_constants.hpp"
#include "pecka_tvmc/msg/pid_limits.hpp"
#include "pecka_tvmc/msg/sensor_data.hpp"
#include "pecka_tvmc/msg/target_point.hpp"
#include "pecka_tvmc/msg/thrust.hpp"
#include "pecka_tvmc/msg/thrust_vector.hpp"
#include "pecka_tvmc/srv/get_pid_constants.hpp"
#include "pecka_tvmc/srv/set_control_mode.hpp"

namespace pecka_tvmc {

enum DoFIdx : uint8_t {
  SURGE = 0, SWAY = 1, HEAVE = 2,
  ROLL  = 3, PITCH = 4, YAW  = 5,
  DOF_COUNT = 6
};

class MotionControllerNode : public rclcpp::Node {
 public:
  explicit MotionControllerNode(const rclcpp::NodeOptions& options);
  ~MotionControllerNode() override;

 private:
  // Initialisation
  void declareParameters();
  void loadConfig();
  void initControllers();
  void setupSubscribers();
  void setupPublishers();
  void setupServices();
  void setupTimers();

  // Timer callbacks
  void controlLoopCb();
  void imuWatchdogCb();
  void setpointWatchdogCb();

  // Subscription callbacks
  void imuCb(sensor_msgs::msg::Imu::SharedPtr msg);
  void sensorDataCb(pecka_tvmc::msg::SensorData::SharedPtr msg);
  void commandCb(pecka_tvmc::msg::Command::SharedPtr msg);
  void controlModeCb(pecka_tvmc::msg::ControlMode::SharedPtr msg);
  void currentPointCb(pecka_tvmc::msg::CurrentPoint::SharedPtr msg);
  void targetPointCb(pecka_tvmc::msg::TargetPoint::SharedPtr msg);
  void thrustCb(pecka_tvmc::msg::Thrust::SharedPtr msg);
  void pidConstantsCb(pecka_tvmc::msg::PidConstants::SharedPtr msg);
  void pidLimitsCb(pecka_tvmc::msg::PidLimits::SharedPtr msg);

  // Service handlers
  void handleSetControlMode(
      pecka_tvmc::srv::SetControlMode::Request::SharedPtr req,
      pecka_tvmc::srv::SetControlMode::Response::SharedPtr resp);
  void handleGetPidConstants(
      pecka_tvmc::srv::GetPidConstants::Request::SharedPtr req,
      pecka_tvmc::srv::GetPidConstants::Response::SharedPtr resp);

  // Parameter live-update
  rcl_interfaces::msg::SetParametersResult
  onParamChange(const std::vector<rclcpp::Parameter>& params);
  void applyParamsToPid(uint8_t dof);

  // Control math
  void computeAndPublish();
  void enterSafeState(const char* reason);
  void setControlMode(uint8_t dof, uint8_t mode);
  void createControlTimer(double hz);
  [[nodiscard]] bool imuWatchdogDisabled() const noexcept;
  [[nodiscard]] bool spWatchdogDisabled() const noexcept;

  ThrusterConfig config_;
  std::string    config_path_;

  mutable std::mutex                   state_mtx_;
  std::array<PidController, DOF_COUNT> pids_;
  std::array<uint8_t, DOF_COUNT>       modes_;       // 0=closed, 1=open
  std::array<float,   DOF_COUNT>       dof_thrust_;
  std::vector<float>                   thr_thrust_;  // per-thruster

  std::atomic<bool> imu_ok_{false};
  std::atomic<bool> sp_ok_{false};
  std::atomic<bool> safe_{true};
  rclcpp::Time      last_imu_t_;
  rclcpp::Time      last_sp_t_;
  double            imu_timeout_s_{0.5};
  double            sp_timeout_s_{2.0};
  bool              feed_heave_from_sd_{false};

  // QoS
  rclcpp::QoS sensor_qos_{rclcpp::QoS(10)
      .best_effort().durability_volatile()};
  rclcpp::QoS cmd_qos_{rclcpp::QoS(50).reliable()};

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr          sub_imu_;
  rclcpp::Subscription<pecka_tvmc::msg::SensorData>::SharedPtr    sub_sd_;
  rclcpp::Subscription<pecka_tvmc::msg::Command>::SharedPtr       sub_cmd_;
  rclcpp::Subscription<pecka_tvmc::msg::ControlMode>::SharedPtr   sub_mode_;
  rclcpp::Subscription<pecka_tvmc::msg::CurrentPoint>::SharedPtr  sub_cur_;
  rclcpp::Subscription<pecka_tvmc::msg::TargetPoint>::SharedPtr   sub_tgt_;
  rclcpp::Subscription<pecka_tvmc::msg::Thrust>::SharedPtr        sub_thr_;
  rclcpp::Subscription<pecka_tvmc::msg::PidConstants>::SharedPtr  sub_pid_k_;
  rclcpp::Subscription<pecka_tvmc::msg::PidLimits>::SharedPtr     sub_pid_l_;

  // Publishers
  rclcpp::Publisher<pecka_tvmc::msg::ThrustVector>::SharedPtr     pub_tv_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr  pub_raw_;

  // Services
  rclcpp::Service<pecka_tvmc::srv::SetControlMode>::SharedPtr   svc_mode_;
  rclcpp::Service<pecka_tvmc::srv::GetPidConstants>::SharedPtr  svc_pid_;

  // Timers
  rclcpp::TimerBase::SharedPtr timer_ctrl_;
  rclcpp::TimerBase::SharedPtr timer_imu_wdg_;
  rclcpp::TimerBase::SharedPtr timer_sp_wdg_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  
  static inline constexpr std::array<const char*, DOF_COUNT> kDofNames{
      "surge", "sway", "heave", "roll", "pitch", "yaw"};
};

}  // namespace pecka_tvmc
