#include "pecka_tvmc/motion_controller_node.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace pecka_tvmc {

using namespace std::chrono_literals;

// ── constructor
MotionControllerNode::MotionControllerNode(const rclcpp::NodeOptions& opts)
    : rclcpp::Node("motion_controller", opts)
{
  RCLCPP_INFO(get_logger(), "MotionControllerNode starting…");
  declareParameters();
  loadConfig();
  initControllers();
  setupSubscribers();
  setupPublishers();
  setupServices();
  setupTimers();
  last_imu_t_ = last_sp_t_ = now();
  last_open_t_.fill(last_sp_t_);
  has_open_cmd_.fill(false);
  manual_thrust_.fill(0.0f);
  override_active_.fill(false);
  has_sensor_.fill(false);
  RCLCPP_INFO(get_logger(), "MotionControllerNode ready — %d thrusters (safe until IMU & setpoint)",
              config_.spec.number_of_thrusters);
}

MotionControllerNode::~MotionControllerNode() {
  RCLCPP_INFO(get_logger(), "MotionControllerNode shutting down");
  if (rclcpp::ok()) {
    enterSafeState("node shutdown");
  }
}

// ── declareParameters
void MotionControllerNode::declareParameters() {
  const std::string pkg_share =
      ament_index_cpp::get_package_share_directory("pecka_tvmc");

  auto desc = [](const std::string& d, bool ro = false) {
    rcl_interfaces::msg::ParameterDescriptor pd;
    pd.description = d; pd.read_only = ro; return pd;
  };

  declare_parameter("config_path",
      pkg_share + "/config/config.json",
      desc("Thruster config JSON path", true));
  declare_parameter("control_loop_hz",       100.0, desc("Control loop Hz"));
  declare_parameter("imu_timeout_sec",         0.5, desc("SensorData watchdog timeout s (>=3600 or <=0 disables)"));
  declare_parameter("setpoint_timeout_sec",    2.0, desc("Setpoint watchdog timeout s (>=3600 or <=0 disables)"));
  declare_parameter("open_loop_timeout_sec",   1.0, desc("Per-DoF open-loop command TTL s (>=3600 or <=0 disables)"));
  declare_parameter("manual_pid_mode", "override_capture",
      desc("Manual input behavior on CLOSED_LOOP DoFs: override_capture | additive | reject"));

  for (uint8_t d = 0; d < DOF_COUNT; ++d) {
    if (!dofHasPid(d)) continue;
    const std::string pfx = std::string("pid.") + kDofNames[d];
    declare_parameter(pfx + ".kp",               1.0,  desc("Kp " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".ki",               0.0,  desc("Ki " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".kd",               0.0,  desc("Kd " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".ko",               0.0,  desc("Feed-forward " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".acceptable_error", 0.01, desc("Deadband " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".derivative_n",    10.0,  desc("Deriv LP N " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".output_min",    -100.0,  desc("Output min " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".output_max",     100.0,  desc("Output max " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".integral_min",   -50.0,  desc("Integral min " + std::string(kDofNames[d])));
    declare_parameter(pfx + ".integral_max",    50.0,  desc("Integral max " + std::string(kDofNames[d])));
  }

  param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter>& p) {
        return onParamChange(p); });
}

// ── loadConfig
void MotionControllerNode::loadConfig() {
  config_path_         = get_parameter("config_path").as_string();
  imu_timeout_s_       = get_parameter("imu_timeout_sec").as_double();
  sp_timeout_s_        = get_parameter("setpoint_timeout_sec").as_double();
  open_loop_timeout_s_ = get_parameter("open_loop_timeout_sec").as_double();
  const std::string mode_str = get_parameter("manual_pid_mode").as_string();
  if (!parseManualPidMode(mode_str, manual_pid_mode_)) {
    RCLCPP_WARN(get_logger(),
        "Unknown manual_pid_mode '%s' — defaulting to 'override_capture'", mode_str.c_str());
    manual_pid_mode_ = ManualPidMode::OVERRIDE_CAPTURE;
  }
  try {
    config_ = loadThrusterConfig(config_path_);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(get_logger(), "Config load failed: %s", e.what());
    throw;
  }
}

// ── initControllers
void MotionControllerNode::initControllers() {
  std::lock_guard<std::mutex> lk(state_mtx_);
  for (uint8_t d = 0; d < DOF_COUNT; ++d) {
    modes_[d]           = pecka_tvmc::srv::SetControlMode::Request::OPEN_LOOP;
    dof_thrust_[d]      = 0.0f;
    manual_thrust_[d]   = 0.0f;
    override_active_[d] = false;
    has_open_cmd_[d]    = false;
    if (dofHasPid(d)) applyParamsToPid(d);
  }
  // Angular DoFs use shortest-path error
  pids_[ROLL].setAngular(true);
  pids_[PITCH].setAngular(true);
  pids_[YAW].setAngular(true);

  thr_thrust_.assign(
      static_cast<size_t>(config_.spec.number_of_thrusters), 0.0f);
}

// ── setupSubscribers
void MotionControllerNode::setupSubscribers() {
  sub_sd_ = create_subscription<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", sensor_qos_,
      [this](pecka_tvmc::msg::SensorData::SharedPtr m){ sensorDataCb(m); });

  sub_cmd_ = create_subscription<pecka_tvmc::msg::Command>(
      "/pecka_tvmc/command", cmd_qos_,
      [this](pecka_tvmc::msg::Command::SharedPtr m){ commandCb(m); });

  sub_tgt_ = create_subscription<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", cmd_qos_,
      [this](pecka_tvmc::msg::TargetPoint::SharedPtr m){ targetPointCb(m); });

  sub_thr_ = create_subscription<pecka_tvmc::msg::Thrust>(
      "/pecka_tvmc/thrust_cmd", cmd_qos_,
      [this](pecka_tvmc::msg::Thrust::SharedPtr m){ thrustCb(m); });

  sub_multi_thr_ = create_subscription<pecka_tvmc::msg::MultiDofThrust>(
      "/pecka_tvmc/multi_dof_thrust", cmd_qos_,
      [this](pecka_tvmc::msg::MultiDofThrust::SharedPtr m){ multiDofThrustCb(m); });
}

// ── setupPublishers
void MotionControllerNode::setupPublishers() {
  // Normalised per-thruster thrust vector → PwmBridgeNode & diagnostics (RELIABLE so zeros never drop)
  pub_tv_ = create_publisher<pecka_tvmc::msg::ThrustVector>(
      "/pecka_tvmc/thrust", cmd_qos_);
  pub_state_ = create_publisher<pecka_tvmc::msg::ControllerState>(
      "/pecka_tvmc/controller_state", sensor_qos_);
}

// ── setupServices
void MotionControllerNode::setupServices() {
  svc_mode_ = create_service<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode",
      [this](pecka_tvmc::srv::SetControlMode::Request::SharedPtr req,
             pecka_tvmc::srv::SetControlMode::Response::SharedPtr resp){
        handleSetControlMode(req, resp); });
}

// ── setupTimers
void MotionControllerNode::createControlTimer(double hz) {
  if (!std::isfinite(hz) || hz <= 0.0) {
    throw std::invalid_argument("control_loop_hz must be > 0");
  }
  const auto ctrl_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / hz));
  timer_ctrl_ = rclcpp::create_timer(
      this, get_clock(), ctrl_period, [this]{ controlLoopCb(); });
}

void MotionControllerNode::setupTimers() {
  const double hz = get_parameter("control_loop_hz").as_double();
  createControlTimer(hz);
  timer_imu_wdg_ = rclcpp::create_timer(
      this, get_clock(), 100ms, [this]{ imuWatchdogCb(); });
  timer_sp_wdg_  = rclcpp::create_timer(
      this, get_clock(), 500ms, [this]{ setpointWatchdogCb(); });
}

bool MotionControllerNode::imuWatchdogDisabled() const noexcept {
  return imu_timeout_s_ <= 0.0 || imu_timeout_s_ >= 3600.0;
}

bool MotionControllerNode::spWatchdogDisabled() const noexcept {
  return sp_timeout_s_ <= 0.0 || sp_timeout_s_ >= 3600.0;
}

bool MotionControllerNode::openLoopTimeoutDisabled() const noexcept {
  return open_loop_timeout_s_ <= 0.0 || open_loop_timeout_s_ >= 3600.0;
}

bool MotionControllerNode::parseManualPidMode(
    const std::string& name, ManualPidMode& out) noexcept {
  if (name == "override_capture") { out = ManualPidMode::OVERRIDE_CAPTURE; return true; }
  if (name == "additive")         { out = ManualPidMode::ADDITIVE;         return true; }
  if (name == "reject")           { out = ManualPidMode::REJECT;           return true; }
  return false;
}

// ── controlLoopCb
void MotionControllerNode::controlLoopCb() {
  if (safe_.load(std::memory_order_relaxed)) return;
  computeAndPublish();
}

// ── Watchdogs
void MotionControllerNode::imuWatchdogCb() {
  double age = 0.0;
  bool disabled = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    disabled = imuWatchdogDisabled();
    age = (now() - last_imu_t_).nanoseconds() * 1e-9;
  }
  if (!disabled && age > imu_timeout_s_) {
    imu_ok_.store(false);
    if (!safe_.load()) {
      RCLCPP_WARN(get_logger(), "[WDG] IMU stale (%.2f s) — safe state", age);
      enterSafeState("IMU timeout");
    }
  }
}

void MotionControllerNode::setpointWatchdogCb() {
  double age = 0.0;
  bool disabled = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    disabled = spWatchdogDisabled();
    age = (now() - last_sp_t_).nanoseconds() * 1e-9;
  }
  if (!disabled && age > sp_timeout_s_) {
    sp_ok_.store(false);
    if (!safe_.load()) {
      RCLCPP_WARN(get_logger(), "[WDG] Setpoint stale (%.2f s) — safe state", age);
      enterSafeState("setpoint timeout");
    }
  }
}

// ── sensorDataCb — unified sensor feed (roll/pitch/yaw + depth) & IMU watchdog
void MotionControllerNode::sensorDataCb(
    pecka_tvmc::msg::SensorData::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  last_imu_t_ = now();
  const bool was_ok = imu_ok_.exchange(true);
  if (safe_.load() && (sp_ok_.load() || spWatchdogDisabled())) {
    safe_.store(false);
    RCLCPP_INFO(get_logger(), "[WDG] SensorData %s — control active",
                was_ok ? "healthy" : "recovered");
  }

  struct { uint8_t dof; float val; } feeds[] = {
      {ROLL,  msg->roll},
      {PITCH, msg->pitch},
      {YAW,   msg->yaw},
  };
  for (auto& f : feeds) {
    if (std::isfinite(f.val)) {
      pids_[f.dof].setCurrent(f.val);
      has_sensor_[f.dof] = true;
    }
  }
  if (msg->depth_valid && std::isfinite(msg->depth)) {
    pids_[HEAVE].setCurrent(msg->depth);
    has_sensor_[HEAVE] = true;
  }
}

// ── computeAndPublish
void MotionControllerNode::computeAndPublish() {
  std::vector<float> out_thrust;
  pecka_tvmc::msg::ControllerState state_msg;
  const auto stamp = now();
  const double now_sec = stamp.seconds();

  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    // Update closed-loop PID outputs, handle manual-over-PID, and expire stale manual commands
    if (!safe_.load()) {
      const bool check_open_ttl = !openLoopTimeoutDisabled();
      for (uint8_t d = 0; d < DOF_COUNT; ++d) {
        if (check_open_ttl && has_open_cmd_[d]) {
          const double open_age = (stamp - last_open_t_[d]).nanoseconds() * 1e-9;
          if (open_age > open_loop_timeout_s_) {
            if (modes_[d] == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP) {
              releaseClosedLoopManualLocked(d, "timeout");
            } else {
              dof_thrust_[d]   = 0.0f;
              has_open_cmd_[d] = false;
              RCLCPP_INFO(get_logger(),
                  "[WDG] Open-loop %s command stale (%.2f s) — zeroed",
                  kDofNames[d], open_age);
            }
          }
        }

        if (modes_[d] == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP) {
          if (override_active_[d]) {
            if (manual_pid_mode_ == ManualPidMode::OVERRIDE_CAPTURE) {
              dof_thrust_[d] = manual_thrust_[d];
            } else if (manual_pid_mode_ == ManualPidMode::ADDITIVE) {
              const auto& lim = pids_[d].limits();
              dof_thrust_[d] = std::clamp(
                  pids_[d].update(now_sec) + manual_thrust_[d],
                  lim.output_min, lim.output_max);
            } else {
              dof_thrust_[d] = pids_[d].update(now_sec);
            }
          } else {
            dof_thrust_[d] = pids_[d].update(now_sec);
          }
        }
      }
    }

    // Thruster allocation: sum DoF contributions
    const std::array<const std::vector<float>*, DOF_COUNT> maps{
        &config_.vectors.surge, &config_.vectors.sway,  &config_.vectors.heave,
        &config_.vectors.roll,  &config_.vectors.pitch, &config_.vectors.yaw};

    const size_t n = thr_thrust_.size();
    for (size_t i = 0; i < n; ++i) {
      float t = 0.0f;
      for (uint8_t d = 0; d < DOF_COUNT; ++d)
        t += dof_thrust_[d] * (*maps[d])[i];
      thr_thrust_[i] = t;
    }

    // [FIX-2] Uniform vector normalisation — preserves heading when saturated
    float max_abs = config_.spec.max_thrust;
    for (float v : thr_thrust_) max_abs = std::max(max_abs, std::abs(v));
    if (max_abs > config_.spec.max_thrust) {
      const float scale = config_.spec.max_thrust / max_abs;
      for (float& v : thr_thrust_) v *= scale;
    }
    out_thrust = thr_thrust_;

    state_msg.header.stamp    = stamp;
    state_msg.header.frame_id = "base_link";
    for (uint8_t d = 0; d < DOF_COUNT; ++d) {
      state_msg.modes[d]           = modes_[d];
      state_msg.override_active[d] = override_active_[d];
      state_msg.targets[d]         = pids_[d].target();
      state_msg.measurements[d]    = pids_[d].current();
      state_msg.dof_thrust[d]      = dof_thrust_[d];
    }
  }

  // Stamped thruster vector → PwmBridgeNode & diagnostics
  pecka_tvmc::msg::ThrustVector tv;
  tv.header.stamp    = stamp;
  tv.header.frame_id = "base_link";
  tv.thrust          = std::move(out_thrust);
  pub_tv_->publish(tv);
  pub_state_->publish(state_msg);
}

// ── enterSafeState
void MotionControllerNode::enterSafeState(const char* reason) {
  RCLCPP_WARN(get_logger(), "SAFE STATE: %s", reason);
  safe_.store(true);
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    for (uint8_t d = 0; d < DOF_COUNT; ++d) {
      dof_thrust_[d]      = 0.0f;
      manual_thrust_[d]   = 0.0f;
      override_active_[d] = false;
      has_open_cmd_[d]    = false;
    }
    std::fill(thr_thrust_.begin(), thr_thrust_.end(), 0.0f);
    for (auto& p : pids_) p.reset();
  }
  computeAndPublish();   // push zeros immediately
}

// ── setControlMode
void MotionControllerNode::setControlMode(uint8_t dof, uint8_t mode) {
  modes_[dof]           = mode;
  has_open_cmd_[dof]    = false;
  manual_thrust_[dof]   = 0.0f;
  override_active_[dof] = false;
  if (mode == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP)
    pids_[dof].reset();
  else
    dof_thrust_[dof] = 0.0f;
}

void MotionControllerNode::releaseClosedLoopManualLocked(uint8_t dof, const char* reason) {
  manual_thrust_[dof]   = 0.0f;
  override_active_[dof] = false;
  has_open_cmd_[dof]    = false;
  if (manual_pid_mode_ == ManualPidMode::OVERRIDE_CAPTURE) {
    if (has_sensor_[dof]) {
      const float captured = pids_[dof].current();
      pids_[dof].setTarget(captured);
      pids_[dof].resetBumpless();
      RCLCPP_INFO(get_logger(),
          "[DoF %s] Override ended (%s) — captured target %.3f",
          kDofNames[dof], reason, captured);
    } else {
      pids_[dof].resetBumpless();
    }
  }
}

bool MotionControllerNode::applyManualThrustLocked(
    uint8_t dof, float thrust, const rclcpp::Time& t) {
  if (modes_[dof] == pecka_tvmc::srv::SetControlMode::Request::OPEN_LOOP) {
    dof_thrust_[dof]   = thrust;
    last_open_t_[dof]  = t;
    has_open_cmd_[dof] = (std::abs(thrust) > 1e-6f);
    return true;
  }

  if (manual_pid_mode_ == ManualPidMode::REJECT) {
    if (std::abs(thrust) > 1e-4f) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
          "[DoF %s] Closed-loop active (manual_pid_mode=reject), cannot set thrust",
          kDofNames[dof]);
    }
    return false;
  }

  if (std::abs(thrust) > 1e-4f) {
    const auto& lim = pids_[dof].limits();
    const bool entering = !override_active_[dof];
    manual_thrust_[dof]   = std::clamp(thrust, lim.output_min, lim.output_max);
    override_active_[dof] = true;
    last_open_t_[dof]     = t;
    has_open_cmd_[dof]    = true;
    if (manual_pid_mode_ == ManualPidMode::OVERRIDE_CAPTURE) {
      dof_thrust_[dof] = manual_thrust_[dof];
      if (entering) {
        RCLCPP_INFO(get_logger(),
            "[DoF %s] Manual override active (thrust=%.1f)",
            kDofNames[dof], manual_thrust_[dof]);
      }
    }
    return true;
  }

  if (override_active_[dof]) {
    releaseClosedLoopManualLocked(dof, "manual release");
    return true;
  }
  return false;
}

void MotionControllerNode::maybeWakeFromSetpoint(bool imu_ready, const char* source) {
  const bool was_ok = sp_ok_.exchange(true);
  if (safe_.load() && imu_ready) {
    safe_.store(false);
    RCLCPP_INFO(get_logger(), "[WDG] %s %s — control active",
                source, was_ok ? "received" : "recovered");
  }
}

// ── Subscription callbacks
void MotionControllerNode::commandCb(pecka_tvmc::msg::Command::SharedPtr msg) {
  switch (msg->command) {
    case pecka_tvmc::msg::Command::REFRESH:
      computeAndPublish(); break;
    case pecka_tvmc::msg::Command::RESET_THRUSTERS:
      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        for (uint8_t d = 0; d < DOF_COUNT; ++d) {
          setControlMode(d, pecka_tvmc::srv::SetControlMode::Request::OPEN_LOOP);
        }
      }
      computeAndPublish(); break;
    case pecka_tvmc::msg::Command::SHUT_DOWN:
      enterSafeState("SHUT_DOWN command"); break;
    default:
      RCLCPP_WARN(get_logger(), "Unknown command %d", msg->command);
  }
}

void MotionControllerNode::targetPointCb(pecka_tvmc::msg::TargetPoint::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT || !std::isfinite(msg->target)) return;
  bool imu_ready = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    pids_[msg->dof].setTarget(msg->target);
    last_sp_t_ = now();
    imu_ready = imu_ok_.load() || imuWatchdogDisabled();
  }
  maybeWakeFromSetpoint(imu_ready, "Setpoint");
}

void MotionControllerNode::thrustCb(pecka_tvmc::msg::Thrust::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT || !std::isfinite(msg->thrust)) return;
  const auto t = now();
  bool imu_ready = false;
  bool applied = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    applied = applyManualThrustLocked(msg->dof, msg->thrust, t);
    if (applied) {
      last_sp_t_ = t;
      imu_ready = imu_ok_.load() || imuWatchdogDisabled();
    }
  }
  if (applied) {
    maybeWakeFromSetpoint(imu_ready, "Manual thrust");
  }
}

void MotionControllerNode::multiDofThrustCb(pecka_tvmc::msg::MultiDofThrust::SharedPtr msg) {
  for (uint8_t d = 0; d < DOF_COUNT; ++d) {
    if ((msg->active_mask & (1u << d)) && !std::isfinite(msg->thrust[d])) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Non-finite MultiDofThrust at DoF %u — ignoring packet", d);
      return;
    }
  }

  const auto t = now();
  bool imu_ready = false;
  bool applied_any = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    for (uint8_t d = 0; d < DOF_COUNT; ++d) {
      const bool masked = (msg->active_mask & (1u << d)) != 0;
      if (masked) {
        if (applyManualThrustLocked(d, msg->thrust[d], t)) {
          applied_any = true;
        }
      } else if (msg->clear_unmasked) {
        if (modes_[d] == pecka_tvmc::srv::SetControlMode::Request::OPEN_LOOP) {
          dof_thrust_[d]   = 0.0f;
          has_open_cmd_[d] = false;
          applied_any = true;
        } else if (override_active_[d]) {
          releaseClosedLoopManualLocked(d, "multi-DoF clear");
          applied_any = true;
        }
      }
    }
    if (applied_any) {
      last_sp_t_ = t;
      imu_ready = imu_ok_.load() || imuWatchdogDisabled();
    }
  }
  if (applied_any) {
    maybeWakeFromSetpoint(imu_ready, "Multi-DoF thrust");
  }
}

// ── Service handlers
void MotionControllerNode::handleSetControlMode(
    pecka_tvmc::srv::SetControlMode::Request::SharedPtr req,
    pecka_tvmc::srv::SetControlMode::Response::SharedPtr resp)
{
  bool imu_ready = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (req->apply_all) {
      for (uint8_t d = 0; d < DOF_COUNT; ++d) {
        const uint8_t target_mode =
            (req->mode == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP && !dofHasPid(d))
                ? pecka_tvmc::srv::SetControlMode::Request::OPEN_LOOP
                : req->mode;
        setControlMode(d, target_mode);
      }
      resp->success = true; resp->message = "Applied to supported DoFs";
    } else if (req->dof < DOF_COUNT) {
      if (req->mode == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP && !dofHasPid(req->dof)) {
        resp->success = false;
        resp->message = std::string(kDofNames[req->dof]) + " has no position feedback (open-loop only)";
        return;
      }
      setControlMode(req->dof, req->mode);
      resp->success = true; resp->message = "Applied to DoF " + std::to_string(req->dof);
    } else {
      resp->success = false; resp->message = "Invalid DoF";
      return;
    }
    if (req->mode == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP) {
      last_sp_t_ = now();
      sp_ok_.store(true);
      imu_ready = imu_ok_.load() || imuWatchdogDisabled();
    }
  }
  if (imu_ready && safe_.load()) {
    safe_.store(false);
    RCLCPP_INFO(get_logger(), "[WDG] Closed-loop mode enabled — control active");
  }
}

// ── Parameter live-update
rcl_interfaces::msg::SetParametersResult
MotionControllerNode::onParamChange(const std::vector<rclcpp::Parameter>& params) {
  rcl_interfaces::msg::SetParametersResult r;
  r.successful = true;

  std::lock_guard<std::mutex> lk(state_mtx_);
  for (const auto& p : params) {
    const auto& name = p.get_name();
    if (name == "imu_timeout_sec") {
      imu_timeout_s_ = p.as_double();
      continue;
    }
    if (name == "setpoint_timeout_sec") {
      sp_timeout_s_ = p.as_double();
      continue;
    }
    if (name == "open_loop_timeout_sec") {
      open_loop_timeout_s_ = p.as_double();
      continue;
    }
    if (name == "manual_pid_mode") {
      ManualPidMode parsed{};
      const std::string s = p.as_string();
      if (!parseManualPidMode(s, parsed)) {
        r.successful = false;
        r.reason = "manual_pid_mode must be 'override_capture', 'additive', or 'reject'";
        return r;
      }
      if (manual_pid_mode_ != parsed) {
        for (uint8_t d = 0; d < DOF_COUNT; ++d) {
          if (override_active_[d]) {
            manual_thrust_[d]   = 0.0f;
            override_active_[d] = false;
            has_open_cmd_[d]    = false;
            if (modes_[d] == pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP) {
              pids_[d].resetBumpless();
            }
          }
        }
        manual_pid_mode_ = parsed;
      }
      continue;
    }
    if (name == "control_loop_hz") {
      const double hz = p.as_double();
      if (!std::isfinite(hz) || hz <= 0.0) {
        r.successful = false;
        r.reason = "control_loop_hz must be > 0";
        return r;
      }
      createControlTimer(hz);
      continue;
    }
    for (uint8_t d = 0; d < DOF_COUNT; ++d) {
      if (!dofHasPid(d)) continue;
      const std::string pfx = std::string("pid.") + kDofNames[d] + ".";
      if (name.compare(0, pfx.size(), pfx) == 0) {
        PidController::Gains  g = pids_[d].gains();
        PidController::Limits l = pids_[d].limits();
        const std::string field = name.substr(pfx.size());
        const float val = static_cast<float>(p.as_double());
        if      (field == "kp")               g.kp = val;
        else if (field == "ki")               g.ki = val;
        else if (field == "kd")               g.kd = val;
        else if (field == "ko")               g.ko = val;
        else if (field == "acceptable_error") g.acceptable_error = val;
        else if (field == "derivative_n")     g.derivative_n = val;
        else if (field == "output_min")       l.output_min = val;
        else if (field == "output_max")       l.output_max = val;
        else if (field == "integral_min")     l.integral_min = val;
        else if (field == "integral_max")     l.integral_max = val;
        pids_[d].setGains(g);
        pids_[d].setLimits(l);
        break;
      }
    }
  }
  return r;
}

void MotionControllerNode::applyParamsToPid(uint8_t dof) {
  const std::string pfx = std::string("pid.") + kDofNames[dof];
  PidController::Gains g;
  g.kp               = static_cast<float>(get_parameter(pfx + ".kp").as_double());
  g.ki               = static_cast<float>(get_parameter(pfx + ".ki").as_double());
  g.kd               = static_cast<float>(get_parameter(pfx + ".kd").as_double());
  g.ko               = static_cast<float>(get_parameter(pfx + ".ko").as_double());
  g.acceptable_error = static_cast<float>(get_parameter(pfx + ".acceptable_error").as_double());
  g.derivative_n     = static_cast<float>(get_parameter(pfx + ".derivative_n").as_double());
  pids_[dof].setGains(g);

  PidController::Limits l;
  l.output_min   = static_cast<float>(get_parameter(pfx + ".output_min").as_double());
  l.output_max   = static_cast<float>(get_parameter(pfx + ".output_max").as_double());
  l.integral_min = static_cast<float>(get_parameter(pfx + ".integral_min").as_double());
  l.integral_max = static_cast<float>(get_parameter(pfx + ".integral_max").as_double());
  pids_[dof].setLimits(l);
}


}  // namespace pecka_tvmc

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(pecka_tvmc::MotionControllerNode)
