#pragma once
#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "pecka_tvmc/pid_controller.hpp"
#include "pecka_tvmc/thruster_config.hpp"

#include "pecka_tvmc/msg/command.hpp"
#include "pecka_tvmc/msg/controller_state.hpp"
#include "pecka_tvmc/msg/do_f.hpp"
#include "pecka_tvmc/msg/multi_dof_thrust.hpp"
#include "pecka_tvmc/msg/sensor_data.hpp"
#include "pecka_tvmc/msg/target_point.hpp"
#include "pecka_tvmc/msg/thrust.hpp"
#include "pecka_tvmc/msg/thrust_vector.hpp"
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
  void sensorDataCb(pecka_tvmc::msg::SensorData::SharedPtr msg);
  void commandCb(pecka_tvmc::msg::Command::SharedPtr msg);
  void targetPointCb(pecka_tvmc::msg::TargetPoint::SharedPtr msg);
  void thrustCb(pecka_tvmc::msg::Thrust::SharedPtr msg);
  void multiDofThrustCb(pecka_tvmc::msg::MultiDofThrust::SharedPtr msg);

  // Service handlers
  void handleSetControlMode(
      pecka_tvmc::srv::SetControlMode::Request::SharedPtr req,
      pecka_tvmc::srv::SetControlMode::Response::SharedPtr resp);

  // Parameter live-update
  rcl_interfaces::msg::SetParametersResult
  onParamChange(const std::vector<rclcpp::Parameter>& params);
  void applyParamsToPid(uint8_t dof);

  enum class ManualPidMode : uint8_t {
    OVERRIDE_CAPTURE = 0,
    ADDITIVE         = 1,
    REJECT           = 2,
  };

  // Control math
  void computeAndPublish();
  void enterSafeState(const char* reason);
  void setControlMode(uint8_t dof, uint8_t mode);
  bool applyManualThrustLocked(uint8_t dof, float thrust, const rclcpp::Time& t);
  void releaseClosedLoopManualLocked(uint8_t dof, const char* reason);
  void maybeWakeFromSetpoint(bool imu_ready, const char* source);
  void createControlTimer(double hz);
  [[nodiscard]] bool imuWatchdogDisabled() const noexcept;
  [[nodiscard]] bool spWatchdogDisabled() const noexcept;
  [[nodiscard]] bool openLoopTimeoutDisabled() const noexcept;
  static bool parseManualPidMode(const std::string& name, ManualPidMode& out) noexcept;

  ThrusterConfig config_;
  std::string    config_path_;

  mutable std::mutex                   state_mtx_;
  std::array<PidController, DOF_COUNT> pids_;
  std::array<uint8_t, DOF_COUNT>       modes_;       // 0=closed, 1=open
  std::array<float,   DOF_COUNT>       dof_thrust_;
  std::array<float,   DOF_COUNT>       manual_thrust_{};
  std::array<bool,    DOF_COUNT>       override_active_{};
  std::array<bool,    DOF_COUNT>       has_sensor_{};
  std::array<rclcpp::Time, DOF_COUNT>  last_open_t_;
  std::array<bool,    DOF_COUNT>       has_open_cmd_{};
  std::vector<float>                   thr_thrust_;  // per-thruster

  std::atomic<bool> imu_ok_{false};
  std::atomic<bool> sp_ok_{false};
  std::atomic<bool> safe_{true};
  rclcpp::Time      last_imu_t_;
  rclcpp::Time      last_sp_t_;
  double            imu_timeout_s_{0.5};
  double            sp_timeout_s_{2.0};
  double            open_loop_timeout_s_{1.0};
  ManualPidMode     manual_pid_mode_{ManualPidMode::OVERRIDE_CAPTURE};

  // QoS
  rclcpp::QoS sensor_qos_{rclcpp::QoS(10)
      .best_effort().durability_volatile()};
  rclcpp::QoS cmd_qos_{rclcpp::QoS(50).reliable()};

  // Subscribers
  rclcpp::Subscription<pecka_tvmc::msg::SensorData>::SharedPtr     sub_sd_;
  rclcpp::Subscription<pecka_tvmc::msg::Command>::SharedPtr        sub_cmd_;
  rclcpp::Subscription<pecka_tvmc::msg::TargetPoint>::SharedPtr    sub_tgt_;
  rclcpp::Subscription<pecka_tvmc::msg::Thrust>::SharedPtr         sub_thr_;
  rclcpp::Subscription<pecka_tvmc::msg::MultiDofThrust>::SharedPtr sub_multi_thr_;

  // Publishers
  rclcpp::Publisher<pecka_tvmc::msg::ThrustVector>::SharedPtr    pub_tv_;
  rclcpp::Publisher<pecka_tvmc::msg::ControllerState>::SharedPtr pub_state_;

  // Service
  rclcpp::Service<pecka_tvmc::srv::SetControlMode>::SharedPtr svc_mode_;

  // Timers
  rclcpp::TimerBase::SharedPtr timer_ctrl_;
  rclcpp::TimerBase::SharedPtr timer_imu_wdg_;
  rclcpp::TimerBase::SharedPtr timer_sp_wdg_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  
  static bool dofHasPid(uint8_t d) noexcept {
    return d == HEAVE || d == ROLL || d == PITCH || d == YAW;
  }

  static inline constexpr std::array<const char*, DOF_COUNT> kDofNames{
      "surge", "sway", "heave", "roll", "pitch", "yaw"};
};

}  // namespace pecka_tvmc
