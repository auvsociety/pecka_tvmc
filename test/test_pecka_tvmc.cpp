#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <numeric>
#include <vector>

#include "pecka_tvmc/imu_bridge_node.hpp"
#include "pecka_tvmc/pid_controller.hpp"
#include "pecka_tvmc/pwm_bridge_node.hpp"
#include "pecka_tvmc/thruster_config.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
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
  auto pub = tester->create_publisher<std_msgs::msg::Float32MultiArray>(
      "pecka_tvmc/thrust_raw", rclcpp::QoS(50).reliable());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(bridge);
  exec.add_node(tester);

  // Publish steady surge-like thrust across 6 thrusters for ~180 ms
  std_msgs::msg::Float32MultiArray cmd;
  cmd.data = {50.0f, 50.0f, 50.0f, 0.0f, 0.0f, 0.0f};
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
  cmd.data = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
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

