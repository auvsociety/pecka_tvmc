#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <numeric>
#include <vector>

#include "pecka_tvmc/imu_bridge_node.hpp"
#include "pecka_tvmc/motion_controller_node.hpp"
#include "pecka_tvmc/pid_controller.hpp"
#include "pecka_tvmc/pwm_bridge_node.hpp"
#include "pecka_tvmc/thruster_config.hpp"
#include "pecka_tvmc/msg/command.hpp"
#include "pecka_tvmc/msg/controller_state.hpp"
#include "pecka_tvmc/msg/do_f.hpp"
#include "pecka_tvmc/msg/multi_dof_thrust.hpp"
#include "pecka_tvmc/msg/sensor_data.hpp"
#include "pecka_tvmc/msg/target_point.hpp"
#include "pecka_tvmc/msg/thrust.hpp"
#include "pecka_tvmc/msg/thrust_vector.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "pecka_tvmc/srv/set_control_mode.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

using pecka_tvmc::ImuBridgeNode;
using pecka_tvmc::PidController;

TEST(PidControllerTest, ShortestAngularPathHandlesLargeAndNegativeAngles) {
  EXPECT_NEAR(PidController::shortestAngularPath(1.0f, 359.0f), 2.0f, 1e-4f);
  EXPECT_NEAR(PidController::shortestAngularPath(359.0f, 1.0f), -2.0f, 1e-4f);
  EXPECT_NEAR(PidController::shortestAngularPath(-179.0f, 179.0f), 2.0f, 1e-4f);
  EXPECT_NEAR(PidController::shortestAngularPath(-400.0f, 180.0f), 140.0f, 1e-4f);
  EXPECT_NEAR(PidController::shortestAngularPath(-180.0f, 0.0f), 180.0f, 1e-4f);
}

TEST(PidControllerTest, AngularDerivativeNoSpikeAcrossWraparound) {
  PidController pid;
  PidController::Gains g;
  g.kp = 0.0f;
  g.ki = 0.0f;
  g.kd = 1.0f;
  g.acceptable_error = 0.0f;
  g.derivative_n = 100.0f;
  pid.setGains(g);
  pid.setAngular(true);
  pid.setTarget(0.0f);

  pid.setCurrent(179.0f);
  pid.update(0.00);
  pid.setCurrent(179.5f);
  const float u1 = pid.update(0.01);
  pid.setCurrent(-179.5f);  // +1.0 deg step across +/-180 boundary
  const float u2 = pid.update(0.02);

  // Derivative term should stay negative (~ -100 deg/s), never jump positive
  EXPECT_LT(u1, 0.0f);
  EXPECT_LT(u2, 0.0f);
  EXPECT_GT(u2, -200.0f);
}

TEST(PidControllerTest, LiveGainUpdatePreservesIntegralState) {
  PidController pid;
  PidController::Gains g;
  g.kp = 1.0f;
  g.ki = 1.0f;
  g.kd = 0.0f;
  pid.setGains(g);
  pid.setTarget(10.0f);
  pid.setCurrent(0.0f);

  pid.update(0.00);
  pid.update(0.10);
  const float integ_before = pid.integral();
  EXPECT_GT(integ_before, 0.5f);

  g.kp = 2.0f;
  pid.setGains(g);  // live update without reset
  EXPECT_FLOAT_EQ(pid.integral(), integ_before);
}

TEST(ThrusterConfigTest, LoadsDefaultConfigWithOrthogonalThrustVectors) {
  const auto cfg = pecka_tvmc::loadThrusterConfig(PECKA_TEST_CONFIG_PATH);
  ASSERT_EQ(cfg.spec.number_of_thrusters, 6);

  // Sway is unused in the 3-surge + 3-heave triangular configuration
  for (float v : cfg.vectors.sway) {
    EXPECT_FLOAT_EQ(v, 0.0f);
  }

  auto dot = [](const std::vector<float>& a, const std::vector<float>& b) {
    float s = 0.0f;
    for (size_t i = 0; i < a.size(); ++i) s += a[i] * b[i];
    return s;
  };

  const std::vector<std::vector<float>> vecs = {
      cfg.vectors.surge, cfg.vectors.sway, cfg.vectors.heave,
      cfg.vectors.roll,  cfg.vectors.pitch, cfg.vectors.yaw};
  for (size_t i = 0; i < vecs.size(); ++i) {
    for (size_t j = i + 1; j < vecs.size(); ++j) {
      EXPECT_NEAR(dot(vecs[i], vecs[j]), 0.0f, 1e-4f)
          << "Vectors " << i << " and " << j << " are not orthogonal";
    }
  }
}

TEST(ThrusterConfigTest, DeadbandAndMapInterpolation) {
  EXPECT_EQ(pecka_tvmc::applyDeadband(1520, 1500, 25, 1100, 1900), 1500);
  EXPECT_EQ(pecka_tvmc::applyDeadband(1475, 1500, 25, 1100, 1900), 1500);
  EXPECT_EQ(pecka_tvmc::applyDeadband(1530, 1500, 25, 1100, 1900), 1530);
  EXPECT_EQ(pecka_tvmc::applyDeadband(2100, 1500, 25, 1100, 1900), 1900);
  EXPECT_EQ(pecka_tvmc::applyDeadband(900,  1500, 25, 1100, 1900), 1100);
}

TEST(ImuBridgeMathTest, WrapDeg180AndQuaternionConversion) {
  EXPECT_NEAR(ImuBridgeNode::wrapDeg180(-240.0f), 120.0f, 1e-4f);
  EXPECT_NEAR(ImuBridgeNode::wrapDeg180(-180.0f), 180.0f, 1e-4f);
  EXPECT_NEAR(ImuBridgeNode::wrapDeg180(540.0f), 180.0f, 1e-4f);

  float r = 0.0f, p = 0.0f, y = 0.0f;
  // +90 deg yaw quaternion: w = cos(pi/4), z = sin(pi/4)
  const double c = std::cos(std::numbers::pi / 4.0);
  const double s = std::sin(std::numbers::pi / 4.0);
  ImuBridgeNode::quaternionToEulerDeg(c, 0.0, 0.0, s, r, p, y);
  EXPECT_NEAR(r, 0.0f, 1e-3f);
  EXPECT_NEAR(p, 0.0f, 1e-3f);
  EXPECT_NEAR(y, 90.0f, 1e-3f);
}

TEST(PwmBridgeTest, PeriodicKeepaliveRefreshesSteadyThrustAndDropsToNeutral) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions bridge_opts;
  bridge_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("pwm_keepalive_sec", 0.04),
      rclcpp::Parameter("thrust_timeout_sec", 0.5),
  });
  auto bridge = std::make_shared<pecka_tvmc::PwmBridgeNode>(bridge_opts);
  auto tester = std::make_shared<rclcpp::Node>("pwm_bridge_test_driver");

  std::vector<std::vector<int32_t>> received_pwms;
  auto sub = tester->create_subscription<std_msgs::msg::Int32MultiArray>(
      "/control/pwm", rclcpp::QoS(50).reliable(),
      [&](std_msgs::msg::Int32MultiArray::SharedPtr msg) {
        received_pwms.push_back(msg->data);
      });
  auto pub = tester->create_publisher<pecka_tvmc::msg::ThrustVector>(
      "/pecka_tvmc/thrust", rclcpp::QoS(50).reliable());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(bridge);
  exec.add_node(tester);

  // Publish steady surge-like thrust across 6 thrusters for ~180 ms
  pecka_tvmc::msg::ThrustVector cmd;
  cmd.thrust = {50.0f, 50.0f, 50.0f, 0.0f, 0.0f, 0.0f};
  for (int i = 0; i < 18; ++i) {
    pub->publish(cmd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  size_t active_msgs = 0;
  for (const auto& pwm : received_pwms) {
    ASSERT_EQ(pwm.size(), 6u);
    if (pwm[0] > 1525) {
      EXPECT_GT(pwm[1], 1525);
      EXPECT_GT(pwm[2], 1525);
      EXPECT_EQ(pwm[3], 1500);
      EXPECT_EQ(pwm[4], 1500);
      EXPECT_EQ(pwm[5], 1500);
      ++active_msgs;
    }
  }
  EXPECT_GE(active_msgs, 3u) << "Keepalive did not re-publish steady PWM commands";

  // Transition back to all-zero must publish neutral immediately without wait
  cmd.thrust = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  pub->publish(cmd);
  for (int i = 0; i < 5; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  ASSERT_FALSE(received_pwms.empty());
  const auto& last = received_pwms.back();
  ASSERT_EQ(last.size(), 6u);
  for (int32_t v : last) {
    EXPECT_EQ(v, 1500);
  }
}

TEST(MotionControllerTest, SensorDataDepthValidDrivesHeaveAndResetsSafely) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions mc_opts;
  mc_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("control_loop_hz", 50.0),
      rclcpp::Parameter("imu_timeout_sec", 2.0),
      rclcpp::Parameter("setpoint_timeout_sec", 2.0),
      rclcpp::Parameter("pid.heave.kp", 10.0),
      rclcpp::Parameter("pid.heave.ki", 0.0),
      rclcpp::Parameter("pid.heave.kd", 0.0),
      rclcpp::Parameter("pid.heave.ko", 0.0),
  });
  auto mc = std::make_shared<pecka_tvmc::MotionControllerNode>(mc_opts);
  auto tester = std::make_shared<rclcpp::Node>("mc_test_driver");

  std::vector<float> latest_thrust;
  auto sub_tv = tester->create_subscription<pecka_tvmc::msg::ThrustVector>(
      "/pecka_tvmc/thrust", rclcpp::QoS(50).reliable(),
      [&](pecka_tvmc::msg::ThrustVector::SharedPtr msg) {
        latest_thrust = msg->thrust;
      });
  auto pub_sd = tester->create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", rclcpp::QoS(10).best_effort());
  auto pub_tgt = tester->create_publisher<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", rclcpp::QoS(50).reliable());
  auto pub_cmd = tester->create_publisher<pecka_tvmc::msg::Command>(
      "/pecka_tvmc/command", rclcpp::QoS(50).reliable());
  auto cli_mode = tester->create_client<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(mc);
  exec.add_node(tester);

  ASSERT_TRUE(cli_mode->wait_for_service(std::chrono::seconds(1)));

  // Surge and Sway have no feedback sensors and must reject closed-loop mode
  for (uint8_t ol_dof : {pecka_tvmc::msg::DoF::SURGE, pecka_tvmc::msg::DoF::SWAY}) {
    auto bad_req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
    bad_req->dof = ol_dof;
    bad_req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
    bad_req->apply_all = false;
    auto bad_fut = cli_mode->async_send_request(bad_req);
    while (bad_fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
      exec.spin_some();
    }
    EXPECT_FALSE(bad_fut.get()->success);
  }

  auto req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
  req->dof = pecka_tvmc::msg::DoF::HEAVE;
  req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
  req->apply_all = false;
  auto fut = cli_mode->async_send_request(req);
  while (fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  EXPECT_TRUE(fut.get()->success);

  pecka_tvmc::msg::TargetPoint tgt;
  tgt.dof = pecka_tvmc::msg::DoF::HEAVE;
  tgt.target = 1.0f;
  pub_tgt->publish(tgt);

  pecka_tvmc::msg::SensorData sd;
  sd.depth = 0.0f;
  sd.depth_valid = true;
  for (int i = 0; i < 8; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  const auto cfg = pecka_tvmc::loadThrusterConfig(PECKA_TEST_CONFIG_PATH);
  ASSERT_EQ(latest_thrust.size(), static_cast<size_t>(cfg.spec.number_of_thrusters));
  for (size_t i = 0; i < latest_thrust.size(); ++i) {
    if (std::abs(cfg.vectors.heave[i]) < 1e-4f) {
      EXPECT_FLOAT_EQ(latest_thrust[i], 0.0f) << "thruster " << i;
    } else if (cfg.vectors.heave[i] > 0.0f) {
      EXPECT_GT(latest_thrust[i], 2.0f) << "thruster " << i;
    } else {
      EXPECT_LT(latest_thrust[i], -2.0f) << "thruster " << i;
    }
  }

  pecka_tvmc::msg::Command rst;
  rst.command = pecka_tvmc::msg::Command::RESET_THRUSTERS;
  pub_cmd->publish(rst);
  for (int i = 0; i < 4; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  for (float v : latest_thrust) {
    EXPECT_FLOAT_EQ(v, 0.0f);
  }
}

TEST(MotionControllerTest, MultiDofThrustSimultaneousWithClosedLoopHeave) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions mc_opts;
  mc_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("control_loop_hz", 50.0),
      rclcpp::Parameter("imu_timeout_sec", 2.0),
      rclcpp::Parameter("setpoint_timeout_sec", 2.0),
      rclcpp::Parameter("open_loop_timeout_sec", 1.0),
      rclcpp::Parameter("pid.heave.kp", 10.0),
      rclcpp::Parameter("pid.heave.ki", 0.0),
      rclcpp::Parameter("pid.heave.kd", 0.0),
      rclcpp::Parameter("pid.heave.ko", 0.0),
  });
  auto mc = std::make_shared<pecka_tvmc::MotionControllerNode>(mc_opts);
  auto tester = std::make_shared<rclcpp::Node>("mc_multidof_driver");

  std::vector<float> latest_thrust;
  auto sub_tv = tester->create_subscription<pecka_tvmc::msg::ThrustVector>(
      "/pecka_tvmc/thrust", rclcpp::QoS(50).reliable(),
      [&](pecka_tvmc::msg::ThrustVector::SharedPtr msg) {
        latest_thrust = msg->thrust;
      });
  auto pub_sd = tester->create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", rclcpp::QoS(10).best_effort());
  auto pub_tgt = tester->create_publisher<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", rclcpp::QoS(50).reliable());
  auto pub_multi = tester->create_publisher<pecka_tvmc::msg::MultiDofThrust>(
      "/pecka_tvmc/multi_dof_thrust", rclcpp::QoS(50).reliable());
  auto cli_mode = tester->create_client<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(mc);
  exec.add_node(tester);
  ASSERT_TRUE(cli_mode->wait_for_service(std::chrono::seconds(1)));

  // Enable Heave PID
  auto req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
  req->dof = pecka_tvmc::msg::DoF::HEAVE;
  req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
  req->apply_all = false;
  auto fut = cli_mode->async_send_request(req);
  while (fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  ASSERT_TRUE(fut.get()->success);

  pecka_tvmc::msg::TargetPoint tgt;
  tgt.dof = pecka_tvmc::msg::DoF::HEAVE;
  tgt.target = 1.0f;
  pub_tgt->publish(tgt);

  pecka_tvmc::msg::SensorData sd;
  sd.depth = 0.0f;
  sd.depth_valid = true;
  pub_sd->publish(sd);

  // Send simultaneous Surge=40 + Yaw=30 atomically
  pecka_tvmc::msg::MultiDofThrust mcmd;
  mcmd.thrust = {40.0f, 0.0f, 0.0f, 0.0f, 0.0f, 30.0f};
  mcmd.active_mask = pecka_tvmc::msg::MultiDofThrust::ALL_MASK;
  mcmd.clear_unmasked = true;
  pub_multi->publish(mcmd);

  for (int i = 0; i < 6; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  const auto cfg = pecka_tvmc::loadThrusterConfig(PECKA_TEST_CONFIG_PATH);
  ASSERT_EQ(latest_thrust.size(), 6u);
  for (size_t i = 0; i < 6; ++i) {
    const float expected =
        40.0f * cfg.vectors.surge[i] +
        30.0f * cfg.vectors.yaw[i] +
        10.0f * cfg.vectors.heave[i];
    EXPECT_NEAR(latest_thrust[i], expected, 1e-2f) << "thruster " << i;
  }

  // Partial update: update Surge=20 only with clear_unmasked=false -> Yaw=30 persists
  pecka_tvmc::msg::MultiDofThrust partial;
  partial.thrust = {20.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  partial.active_mask = pecka_tvmc::msg::MultiDofThrust::SURGE_MASK;
  partial.clear_unmasked = false;
  pub_multi->publish(partial);

  for (int i = 0; i < 5; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  for (size_t i = 0; i < 6; ++i) {
    const float expected =
        20.0f * cfg.vectors.surge[i] +
        30.0f * cfg.vectors.yaw[i] +
        10.0f * cfg.vectors.heave[i];
    EXPECT_NEAR(latest_thrust[i], expected, 1e-2f) << "partial thruster " << i;
  }

  // Partial update with clear_unmasked=true -> Yaw zeroes, Heave PID stays active
  partial.clear_unmasked = true;
  pub_multi->publish(partial);
  for (int i = 0; i < 5; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  for (size_t i = 0; i < 6; ++i) {
    const float expected =
        20.0f * cfg.vectors.surge[i] +
        10.0f * cfg.vectors.heave[i];
    EXPECT_NEAR(latest_thrust[i], expected, 1e-2f) << "cleared thruster " << i;
  }
}

TEST(MotionControllerTest, PerDofOpenLoopTimeoutZeroesStaleDofOnly) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions mc_opts;
  mc_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("control_loop_hz", 100.0),
      rclcpp::Parameter("imu_timeout_sec", 2.0),
      rclcpp::Parameter("setpoint_timeout_sec", 2.0),
      rclcpp::Parameter("open_loop_timeout_sec", 0.08),
      rclcpp::Parameter("pid.heave.kp", 10.0),
      rclcpp::Parameter("pid.heave.ki", 0.0),
      rclcpp::Parameter("pid.heave.kd", 0.0),
      rclcpp::Parameter("pid.heave.ko", 0.0),
  });
  auto mc = std::make_shared<pecka_tvmc::MotionControllerNode>(mc_opts);
  auto tester = std::make_shared<rclcpp::Node>("mc_ttl_driver");

  std::vector<float> latest_thrust;
  auto sub_tv = tester->create_subscription<pecka_tvmc::msg::ThrustVector>(
      "/pecka_tvmc/thrust", rclcpp::QoS(50).reliable(),
      [&](pecka_tvmc::msg::ThrustVector::SharedPtr msg) {
        latest_thrust = msg->thrust;
      });
  auto pub_sd = tester->create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", rclcpp::QoS(10).best_effort());
  auto pub_tgt = tester->create_publisher<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", rclcpp::QoS(50).reliable());
  auto pub_thr = tester->create_publisher<pecka_tvmc::msg::Thrust>(
      "/pecka_tvmc/thrust_cmd", rclcpp::QoS(50).reliable());
  auto pub_multi = tester->create_publisher<pecka_tvmc::msg::MultiDofThrust>(
      "/pecka_tvmc/multi_dof_thrust", rclcpp::QoS(50).reliable());
  auto cli_mode = tester->create_client<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(mc);
  exec.add_node(tester);
  ASSERT_TRUE(cli_mode->wait_for_service(std::chrono::seconds(1)));

  auto req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
  req->dof = pecka_tvmc::msg::DoF::HEAVE;
  req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
  req->apply_all = false;
  auto fut = cli_mode->async_send_request(req);
  while (fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  ASSERT_TRUE(fut.get()->success);

  pecka_tvmc::msg::TargetPoint tgt;
  tgt.dof = pecka_tvmc::msg::DoF::HEAVE;
  tgt.target = 1.0f;
  pub_tgt->publish(tgt);

  pecka_tvmc::msg::SensorData sd;
  sd.depth = 0.0f;
  sd.depth_valid = true;
  pub_sd->publish(sd);

  // Initial simultaneous Surge=40 + Yaw=30
  pecka_tvmc::msg::MultiDofThrust mcmd;
  mcmd.thrust = {40.0f, 0.0f, 0.0f, 0.0f, 0.0f, 30.0f};
  mcmd.active_mask = pecka_tvmc::msg::MultiDofThrust::ALL_MASK;
  mcmd.clear_unmasked = true;
  pub_multi->publish(mcmd);
  exec.spin_some();

  // Keep refreshing ONLY SURGE for 160 ms (> 80 ms TTL); YAW must expire to 0
  pecka_tvmc::msg::Thrust surge_only;
  surge_only.dof = pecka_tvmc::msg::DoF::SURGE;
  surge_only.thrust = 40.0f;
  for (int i = 0; i < 8; ++i) {
    pub_sd->publish(sd);
    pub_thr->publish(surge_only);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  const auto cfg = pecka_tvmc::loadThrusterConfig(PECKA_TEST_CONFIG_PATH);
  ASSERT_EQ(latest_thrust.size(), 6u);
  for (size_t i = 0; i < 6; ++i) {
    const float expected =
        40.0f * cfg.vectors.surge[i] +
        10.0f * cfg.vectors.heave[i];
    EXPECT_NEAR(latest_thrust[i], expected, 1e-2f) << "ttl thruster " << i;
  }
}

TEST(MotionControllerTest, ManualOverrideCaptureOnClosedLoopHeave) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions mc_opts;
  mc_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("control_loop_hz", 100.0),
      rclcpp::Parameter("imu_timeout_sec", 2.0),
      rclcpp::Parameter("setpoint_timeout_sec", 2.0),
      rclcpp::Parameter("open_loop_timeout_sec", 1.0),
      rclcpp::Parameter("manual_pid_mode", std::string("override_capture")),
      rclcpp::Parameter("pid.heave.kp", 20.0),
      rclcpp::Parameter("pid.heave.ki", 5.0),
      rclcpp::Parameter("pid.heave.kd", 0.0),
      rclcpp::Parameter("pid.heave.ko", 15.0),
      rclcpp::Parameter("pid.heave.acceptable_error", 0.005),
  });
  auto mc = std::make_shared<pecka_tvmc::MotionControllerNode>(mc_opts);
  auto tester = std::make_shared<rclcpp::Node>("mc_override_driver");

  pecka_tvmc::msg::ControllerState latest_state;
  bool has_state = false;
  auto sub_st = tester->create_subscription<pecka_tvmc::msg::ControllerState>(
      "/pecka_tvmc/controller_state", rclcpp::QoS(10).best_effort(),
      [&](pecka_tvmc::msg::ControllerState::SharedPtr msg) {
        latest_state = *msg;
        has_state = true;
      });
  auto pub_sd = tester->create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", rclcpp::QoS(10).best_effort());
  auto pub_tgt = tester->create_publisher<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", rclcpp::QoS(50).reliable());
  auto pub_multi = tester->create_publisher<pecka_tvmc::msg::MultiDofThrust>(
      "/pecka_tvmc/multi_dof_thrust", rclcpp::QoS(50).reliable());
  auto cli_mode = tester->create_client<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(mc);
  exec.add_node(tester);
  ASSERT_TRUE(cli_mode->wait_for_service(std::chrono::seconds(1)));

  auto req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
  req->dof = pecka_tvmc::msg::DoF::HEAVE;
  req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
  req->apply_all = false;
  auto fut = cli_mode->async_send_request(req);
  while (fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  ASSERT_TRUE(fut.get()->success);

  pecka_tvmc::msg::TargetPoint tgt;
  tgt.dof = pecka_tvmc::msg::DoF::HEAVE;
  tgt.target = 0.10f;
  pub_tgt->publish(tgt);

  pecka_tvmc::msg::SensorData sd;
  sd.depth = 0.10f;
  sd.depth_valid = true;
  for (int i = 0; i < 4; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }

  // Apply simultaneous manual SURGE=30 + manual HEAVE override=40 while depth moves to 0.23 m
  pecka_tvmc::msg::MultiDofThrust ovr;
  ovr.thrust = {30.0f, 0.0f, 40.0f, 0.0f, 0.0f, 0.0f};
  ovr.active_mask = pecka_tvmc::msg::MultiDofThrust::ALL_MASK;
  ovr.clear_unmasked = true;
  pub_multi->publish(ovr);

  sd.depth = 0.23f;
  for (int i = 0; i < 6; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_TRUE(has_state);
  EXPECT_TRUE(latest_state.override_active[pecka_tvmc::msg::DoF::HEAVE]);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::HEAVE], 40.0f, 1e-2f);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::SURGE], 30.0f, 1e-2f);

  // Release manual HEAVE while keeping SURGE=30 -> must capture 0.23 m and resume PID at ko=15
  ovr.thrust = {30.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  pub_multi->publish(ovr);
  for (int i = 0; i < 5; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_FALSE(latest_state.override_active[pecka_tvmc::msg::DoF::HEAVE]);
  EXPECT_NEAR(latest_state.targets[pecka_tvmc::msg::DoF::HEAVE], 0.23f, 1e-3f);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::HEAVE], 15.0f, 0.5f);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::SURGE], 30.0f, 1e-2f);
}

TEST(MotionControllerTest, ManualOverrideTimeoutCapturesTargetSafely) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions mc_opts;
  mc_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("control_loop_hz", 100.0),
      rclcpp::Parameter("imu_timeout_sec", 2.0),
      rclcpp::Parameter("setpoint_timeout_sec", 2.0),
      rclcpp::Parameter("open_loop_timeout_sec", 0.08),
      rclcpp::Parameter("manual_pid_mode", std::string("override_capture")),
      rclcpp::Parameter("pid.yaw.kp", 4.0),
      rclcpp::Parameter("pid.yaw.ki", 0.0),
      rclcpp::Parameter("pid.yaw.kd", 0.0),
      rclcpp::Parameter("pid.yaw.ko", 0.0),
  });
  auto mc = std::make_shared<pecka_tvmc::MotionControllerNode>(mc_opts);
  auto tester = std::make_shared<rclcpp::Node>("mc_override_ttl_driver");

  pecka_tvmc::msg::ControllerState latest_state;
  bool has_state = false;
  auto sub_st = tester->create_subscription<pecka_tvmc::msg::ControllerState>(
      "/pecka_tvmc/controller_state", rclcpp::QoS(10).best_effort(),
      [&](pecka_tvmc::msg::ControllerState::SharedPtr msg) {
        latest_state = *msg;
        has_state = true;
      });
  auto pub_sd = tester->create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", rclcpp::QoS(10).best_effort());
  auto pub_tgt = tester->create_publisher<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", rclcpp::QoS(50).reliable());
  auto pub_thr = tester->create_publisher<pecka_tvmc::msg::Thrust>(
      "/pecka_tvmc/thrust_cmd", rclcpp::QoS(50).reliable());
  auto cli_mode = tester->create_client<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(mc);
  exec.add_node(tester);
  ASSERT_TRUE(cli_mode->wait_for_service(std::chrono::seconds(1)));

  auto req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
  req->dof = pecka_tvmc::msg::DoF::YAW;
  req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
  req->apply_all = false;
  auto fut = cli_mode->async_send_request(req);
  while (fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  ASSERT_TRUE(fut.get()->success);

  pecka_tvmc::msg::TargetPoint tgt;
  tgt.dof = pecka_tvmc::msg::DoF::YAW;
  tgt.target = 10.0f;
  pub_tgt->publish(tgt);

  pecka_tvmc::msg::SensorData sd;
  sd.yaw = 45.0f;
  pub_sd->publish(sd);

  // Send single override pulse on YAW and stop publishing it -> TTL must capture 45.0 deg
  pecka_tvmc::msg::Thrust yaw_ovr;
  yaw_ovr.dof = pecka_tvmc::msg::DoF::YAW;
  yaw_ovr.thrust = 25.0f;
  pub_thr->publish(yaw_ovr);
  exec.spin_some();

  for (int i = 0; i < 8; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(has_state);
  EXPECT_FALSE(latest_state.override_active[pecka_tvmc::msg::DoF::YAW]);
  EXPECT_NEAR(latest_state.targets[pecka_tvmc::msg::DoF::YAW], 45.0f, 1e-2f);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::YAW], 0.0f, 0.5f);
}

TEST(MotionControllerTest, AdditiveAndRejectManualPidModes) {
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct RclcppGuard {
    ~RclcppGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } guard;

  rclcpp::NodeOptions mc_opts;
  mc_opts.parameter_overrides({
      rclcpp::Parameter("config_path", std::string(PECKA_TEST_CONFIG_PATH)),
      rclcpp::Parameter("control_loop_hz", 100.0),
      rclcpp::Parameter("imu_timeout_sec", 2.0),
      rclcpp::Parameter("setpoint_timeout_sec", 2.0),
      rclcpp::Parameter("manual_pid_mode", std::string("additive")),
      rclcpp::Parameter("pid.heave.kp", 10.0),
      rclcpp::Parameter("pid.heave.ki", 0.0),
      rclcpp::Parameter("pid.heave.kd", 0.0),
      rclcpp::Parameter("pid.heave.ko", 15.0),
  });
  auto mc = std::make_shared<pecka_tvmc::MotionControllerNode>(mc_opts);
  auto tester = std::make_shared<rclcpp::Node>("mc_add_reject_driver");

  pecka_tvmc::msg::ControllerState latest_state;
  bool has_state = false;
  auto sub_st = tester->create_subscription<pecka_tvmc::msg::ControllerState>(
      "/pecka_tvmc/controller_state", rclcpp::QoS(10).best_effort(),
      [&](pecka_tvmc::msg::ControllerState::SharedPtr msg) {
        latest_state = *msg;
        has_state = true;
      });
  auto pub_sd = tester->create_publisher<pecka_tvmc::msg::SensorData>(
      "/pecka_tvmc/sensor_data", rclcpp::QoS(10).best_effort());
  auto pub_tgt = tester->create_publisher<pecka_tvmc::msg::TargetPoint>(
      "/pecka_tvmc/target_point", rclcpp::QoS(50).reliable());
  auto pub_thr = tester->create_publisher<pecka_tvmc::msg::Thrust>(
      "/pecka_tvmc/thrust_cmd", rclcpp::QoS(50).reliable());
  auto cli_mode = tester->create_client<pecka_tvmc::srv::SetControlMode>(
      "/pecka_tvmc/set_control_mode");
  auto cli_params = tester->create_client<rcl_interfaces::srv::SetParameters>(
      "/motion_controller/set_parameters");

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(mc);
  exec.add_node(tester);
  ASSERT_TRUE(cli_mode->wait_for_service(std::chrono::seconds(1)));
  ASSERT_TRUE(cli_params->wait_for_service(std::chrono::seconds(1)));

  auto req = std::make_shared<pecka_tvmc::srv::SetControlMode::Request>();
  req->dof = pecka_tvmc::msg::DoF::HEAVE;
  req->mode = pecka_tvmc::srv::SetControlMode::Request::CLOSED_LOOP;
  auto fut = cli_mode->async_send_request(req);
  while (fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  ASSERT_TRUE(fut.get()->success);

  pecka_tvmc::msg::TargetPoint tgt;
  tgt.dof = pecka_tvmc::msg::DoF::HEAVE;
  tgt.target = 0.20f;
  pub_tgt->publish(tgt);

  pecka_tvmc::msg::SensorData sd;
  sd.depth = 0.20f;
  sd.depth_valid = true;

  pecka_tvmc::msg::Thrust heave_trim;
  heave_trim.dof = pecka_tvmc::msg::DoF::HEAVE;
  heave_trim.thrust = 12.0f;
  pub_thr->publish(heave_trim);

  for (int i = 0; i < 5; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  ASSERT_TRUE(has_state);
  EXPECT_TRUE(latest_state.override_active[pecka_tvmc::msg::DoF::HEAVE]);
  EXPECT_NEAR(latest_state.targets[pecka_tvmc::msg::DoF::HEAVE], 0.20f, 1e-3f);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::HEAVE], 27.0f, 0.5f);

  // Switch live to 'reject' -> clears active manual bias and ignores new manual thrust
  auto preq = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter p;
  p.name = "manual_pid_mode";
  p.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
  p.value.string_value = "reject";
  preq->parameters.push_back(p);
  auto pfut = cli_params->async_send_request(preq);
  while (pfut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    exec.spin_some();
  }
  ASSERT_TRUE(pfut.get()->results[0].successful);

  heave_trim.thrust = 50.0f;
  pub_thr->publish(heave_trim);
  for (int i = 0; i < 5; ++i) {
    pub_sd->publish(sd);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_FALSE(latest_state.override_active[pecka_tvmc::msg::DoF::HEAVE]);
  EXPECT_NEAR(latest_state.dof_thrust[pecka_tvmc::msg::DoF::HEAVE], 15.0f, 0.5f);
}

