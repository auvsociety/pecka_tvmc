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
  declare_parameter("control_loop_hz",    100.0, desc("Control loop Hz"));
  declare_parameter("imu_timeout_sec",      0.5, desc("IMU watchdog timeout s (>=3600 or <=0 disables)"));
  declare_parameter("setpoint_timeout_sec", 2.0, desc("Setpoint watchdog timeout s (>=3600 or <=0 disables)"));
  declare_parameter("imu_topic", "/imu/data", desc("Xsens IMU topic", true));
  declare_parameter("feed_heave_from_sensor_data", false,
      desc("Feed HEAVE PID from /pecka_tvmc/sensor_data depth field"));

  for (const char* n : kDofNames) {
    const std::string pfx = std::string("pid.") + n;
    declare_parameter(pfx + ".kp",               1.0,  desc("Kp " + std::string(n)));
    declare_parameter(pfx + ".ki",               0.0,  desc("Ki " + std::string(n)));
    declare_parameter(pfx + ".kd",               0.0,  desc("Kd " + std::string(n)));
    declare_parameter(pfx + ".ko",               0.0,  desc("Feed-forward " + std::string(n)));
    declare_parameter(pfx + ".acceptable_error", 0.01, desc("Deadband " + std::string(n)));
    declare_parameter(pfx + ".derivative_n",    10.0,  desc("Deriv LP N " + std::string(n)));
    declare_parameter(pfx + ".output_min",    -100.0,  desc("Output min " + std::string(n)));
    declare_parameter(pfx + ".output_max",     100.0,  desc("Output max " + std::string(n)));
    declare_parameter(pfx + ".integral_min",   -50.0,  desc("Integral min " + std::string(n)));
    declare_parameter(pfx + ".integral_max",    50.0,  desc("Integral max " + std::string(n)));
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
  feed_heave_from_sd_  = get_parameter("feed_heave_from_sensor_data").as_bool();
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
    modes_[d]      = pecka_tvmc::msg::ControlMode::OPEN_LOOP;
    dof_thrust_[d] = 0.0f;
    applyParamsToPid(d);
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
  const std::string imu_topic = get_parameter("imu_topic").as_string();

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, sensor_qos_,
      [this](sensor_msgs::msg::Imu::SharedPtr m){ imuCb(m); });

  sub_sd_ = create_subscription<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", sensor_qos_,
      [this](pecka_tvmc::msg::SensorData::SharedPtr m){ sensorDataCb(m); });

  // Control topics — topic names kept identical to ROS1 pecka_tvmc namespace
  sub_cmd_ = create_subscription<pecka_tvmc::msg::Command>(
      "pecka_tvmc/control/command", cmd_qos_,
      [this](pecka_tvmc::msg::Command::SharedPtr m){ commandCb(m); });

  sub_mode_ = create_subscription<pecka_tvmc::msg::ControlMode>(
      "pecka_tvmc/control/control_mode", cmd_qos_,
      [this](pecka_tvmc::msg::ControlMode::SharedPtr m){ controlModeCb(m); });

  sub_cur_ = create_subscription<pecka_tvmc::msg::CurrentPoint>(
      "pecka_tvmc/control/current_point", cmd_qos_,
      [this](pecka_tvmc::msg::CurrentPoint::SharedPtr m){ currentPointCb(m); });

  sub_tgt_ = create_subscription<pecka_tvmc::msg::TargetPoint>(
      "pecka_tvmc/control/target_point", cmd_qos_,
      [this](pecka_tvmc::msg::TargetPoint::SharedPtr m){ targetPointCb(m); });

  sub_thr_ = create_subscription<pecka_tvmc::msg::Thrust>(
      "pecka_tvmc/control/thrust", cmd_qos_,
      [this](pecka_tvmc::msg::Thrust::SharedPtr m){ thrustCb(m); });

  sub_pid_k_ = create_subscription<pecka_tvmc::msg::PidConstants>(
      "pecka_tvmc/control/pid_constants", cmd_qos_,
      [this](pecka_tvmc::msg::PidConstants::SharedPtr m){ pidConstantsCb(m); });

  sub_pid_l_ = create_subscription<pecka_tvmc::msg::PidLimits>(
      "pecka_tvmc/control/pid_limits", cmd_qos_,
      [this](pecka_tvmc::msg::PidLimits::SharedPtr m){ pidLimitsCb(m); });
}

// ── setupPublishers
void MotionControllerNode::setupPublishers() {
  // Diagnostic stamped thrust vector
  pub_tv_  = create_publisher<pecka_tvmc::msg::ThrustVector>(
      "pecka_tvmc/thrust", sensor_qos_);
  // Raw Float32MultiArray for PwmBridgeNode — RELIABLE so safe-state zeros never drop
  pub_raw_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "pecka_tvmc/thrust_raw", cmd_qos_);
}

// ── setupServices
void MotionControllerNode::setupServices() {
  svc_mode_ = create_service<pecka_tvmc::srv::SetControlMode>(
      "pecka_tvmc/set_control_mode",
      [this](pecka_tvmc::srv::SetControlMode::Request::SharedPtr req,
             pecka_tvmc::srv::SetControlMode::Response::SharedPtr resp){
        handleSetControlMode(req, resp); });

  svc_pid_ = create_service<pecka_tvmc::srv::GetPidConstants>(
      "pecka_tvmc/get_pid_constants",
      [this](pecka_tvmc::srv::GetPidConstants::Request::SharedPtr req,
             pecka_tvmc::srv::GetPidConstants::Response::SharedPtr resp){
        handleGetPidConstants(req, resp); });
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

// ── imuCb
void MotionControllerNode::imuCb(sensor_msgs::msg::Imu::SharedPtr /*msg*/) {
  bool sp_ready = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    last_imu_t_ = now();
    sp_ready = sp_ok_.load() || spWatchdogDisabled();
  }
  const bool was_ok = imu_ok_.exchange(true);
  if (safe_.load() && sp_ready) {
    safe_.store(false);
    RCLCPP_INFO(get_logger(), "[WDG] IMU %s — control active",
                was_ok ? "healthy" : "recovered");
  }
}

// ── sensorDataCb — main sensor feed
void MotionControllerNode::sensorDataCb(
    pecka_tvmc::msg::SensorData::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  last_imu_t_ = now();
  imu_ok_.store(true);
  if (safe_.load()) {
    if (sp_ok_.load() || spWatchdogDisabled()) {
      safe_.store(false);
      RCLCPP_INFO(get_logger(), "[WDG] SensorData recovered — control active");
    } else {
      return;
    }
  }

  struct { uint8_t dof; float val; } feeds[] = {
      {ROLL,  msg->roll},
      {PITCH, msg->pitch},
      {YAW,   msg->yaw},
  };
  for (auto& f : feeds) {
    if (modes_[f.dof] == pecka_tvmc::msg::ControlMode::CLOSED_LOOP)
      pids_[f.dof].setCurrent(f.val);
  }
  if (feed_heave_from_sd_ &&
      modes_[HEAVE] == pecka_tvmc::msg::ControlMode::CLOSED_LOOP) {
    pids_[HEAVE].setCurrent(msg->depth);
  }
}

// ── computeAndPublish
void MotionControllerNode::computeAndPublish() {
  std::vector<float> out_thrust;
  const auto stamp = now();
  const double now_sec = stamp.seconds();

  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    // Update closed-loop PID outputs (only when not in safe state)
    if (!safe_.load()) {
      for (uint8_t d = 0; d < DOF_COUNT; ++d) {
        if (modes_[d] == pecka_tvmc::msg::ControlMode::CLOSED_LOOP)
          dof_thrust_[d] = pids_[d].update(now_sec);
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
  }

  // Stamped diagnostic
  pecka_tvmc::msg::ThrustVector tv;
  tv.header.stamp    = stamp;
  tv.header.frame_id = "base_link";
  tv.thrust          = out_thrust;
  pub_tv_->publish(tv);

  // Raw array → PwmBridgeNode
  std_msgs::msg::Float32MultiArray raw;
  raw.data = std::move(out_thrust);
  pub_raw_->publish(raw);
}

// ── enterSafeState
void MotionControllerNode::enterSafeState(const char* reason) {
  RCLCPP_WARN(get_logger(), "SAFE STATE: %s", reason);
  safe_.store(true);
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    for (uint8_t d = 0; d < DOF_COUNT; ++d) dof_thrust_[d] = 0.0f;
    std::fill(thr_thrust_.begin(), thr_thrust_.end(), 0.0f);
    for (auto& p : pids_) p.reset();
  }
  computeAndPublish();   // push zeros immediately
}

// ── setControlMode
void MotionControllerNode::setControlMode(uint8_t dof, uint8_t mode) {
  modes_[dof] = mode;
  if (mode == pecka_tvmc::msg::ControlMode::CLOSED_LOOP)
    pids_[dof].reset();
  else
    dof_thrust_[dof] = 0.0f;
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
          setControlMode(d, pecka_tvmc::msg::ControlMode::OPEN_LOOP);
        }
      }
      computeAndPublish(); break;
    case pecka_tvmc::msg::Command::SHUT_DOWN:
      enterSafeState("SHUT_DOWN command"); break;
    default:
      RCLCPP_WARN(get_logger(), "Unknown command %d", msg->command);
  }
}

void MotionControllerNode::controlModeCb(pecka_tvmc::msg::ControlMode::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT) { RCLCPP_ERROR(get_logger(), "Bad DoF %d", msg->dof); return; }
  std::lock_guard<std::mutex> lk(state_mtx_);
  setControlMode(msg->dof, msg->mode);
}

void MotionControllerNode::currentPointCb(pecka_tvmc::msg::CurrentPoint::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT || !std::isfinite(msg->current)) return;
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (safe_.load()) return;
  pids_[msg->dof].setCurrent(msg->current);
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
  const bool was_ok = sp_ok_.exchange(true);
  if (safe_.load() && imu_ready) {
    safe_.store(false);
    RCLCPP_INFO(get_logger(), "[WDG] Setpoint %s — control active",
                was_ok ? "received" : "recovered");
  }
}

void MotionControllerNode::thrustCb(pecka_tvmc::msg::Thrust::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT || !std::isfinite(msg->thrust)) return;
  bool imu_ready = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (modes_[msg->dof] != pecka_tvmc::msg::ControlMode::OPEN_LOOP) {
      RCLCPP_ERROR(get_logger(), "[DoF %d] Closed-loop active, cannot set thrust", msg->dof);
      return;
    }
    dof_thrust_[msg->dof] = msg->thrust;
    last_sp_t_ = now();
    sp_ok_.store(true);
    imu_ready = imu_ok_.load() || imuWatchdogDisabled();
  }
  if (safe_.load() && imu_ready) {
    safe_.store(false);
    RCLCPP_INFO(get_logger(), "[WDG] Manual thrust received — safe state cleared");
  }
}

void MotionControllerNode::pidConstantsCb(pecka_tvmc::msg::PidConstants::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT) return;
  std::lock_guard<std::mutex> lk(state_mtx_);
  PidController::Gains g = pids_[msg->dof].gains();  // preserve derivative_n
  g.kp = msg->kp; g.ki = msg->ki; g.kd = msg->kd;
  g.ko = msg->ko; g.acceptable_error = msg->acceptable_error;
  pids_[msg->dof].setGains(g);
}

void MotionControllerNode::pidLimitsCb(pecka_tvmc::msg::PidLimits::SharedPtr msg) {
  if (msg->dof >= DOF_COUNT) return;
  std::lock_guard<std::mutex> lk(state_mtx_);
  PidController::Limits l;
  l.output_min = msg->output_min; l.output_max = msg->output_max;
  l.integral_min = msg->integral_min; l.integral_max = msg->integral_max;
  pids_[msg->dof].setLimits(l);
}

// ── Service handlers
void MotionControllerNode::handleSetControlMode(
    pecka_tvmc::srv::SetControlMode::Request::SharedPtr req,
    pecka_tvmc::srv::SetControlMode::Response::SharedPtr resp)
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (req->apply_all) {
    for (uint8_t d = 0; d < DOF_COUNT; ++d) setControlMode(d, req->mode);
    resp->success = true; resp->message = "Applied to all DoFs";
  } else if (req->dof < DOF_COUNT) {
    setControlMode(req->dof, req->mode);
    resp->success = true; resp->message = "Applied to DoF " + std::to_string(req->dof);
  } else {
    resp->success = false; resp->message = "Invalid DoF";
  }
}

void MotionControllerNode::handleGetPidConstants(
    pecka_tvmc::srv::GetPidConstants::Request::SharedPtr req,
    pecka_tvmc::srv::GetPidConstants::Response::SharedPtr resp)
{
  if (req->dof >= DOF_COUNT) { resp->success = false; return; }
  std::lock_guard<std::mutex> lk(state_mtx_);
  const auto& g = pids_[req->dof].gains();
  const auto& l = pids_[req->dof].limits();
  resp->kp               = g.kp;
  resp->ki               = g.ki;
  resp->kd               = g.kd;
  resp->ko               = g.ko;
  resp->acceptable_error = g.acceptable_error;
  resp->output_min       = l.output_min;
  resp->output_max       = l.output_max;
  resp->integral_min     = l.integral_min;
  resp->integral_max     = l.integral_max;
  resp->success          = true;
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
    if (name == "feed_heave_from_sensor_data") {
      feed_heave_from_sd_ = p.as_bool();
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
