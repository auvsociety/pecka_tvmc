#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace pecka_tvmc {

class PidController {
 public:
  struct Gains {
    float kp{1.0f};
    float ki{0.0f};
    float kd{0.0f};
    float ko{0.0f};                  // feed-forward / buoyancy trim
    float acceptable_error{0.001f};  // deadband around zero error
    float derivative_n{10.0f};       // derivative LP filter coefficient
  };

  struct Limits {
    float output_min{-100.0f};
    float output_max{100.0f};
    float integral_min{-50.0f};
    float integral_max{50.0f};
  };

  PidController() { reset(); }

  void setGains(const Gains& g, bool reset_state = false) {
    gains_ = g;
    if (reset_state) reset();
  }
  void setLimits(const Limits& l, bool reset_state = false) {
    limits_ = l;
    if (reset_state) reset();
  }
  void setAngular(bool a)        { angular_ = a; }
  void setTarget(float t)        { target_ = t; }
  void setCurrent(float c)       { current_ = c; }

  float update(double now_sec) {
    if (!has_time_) {
      prev_time_sec_ = now_sec;
      prev_current_  = current_;
      has_time_      = true;
      return output_;
    }

    const float dt = static_cast<float>(now_sec - prev_time_sec_);
    prev_time_sec_ = now_sec;

    if (!std::isfinite(dt) || dt <= 0.0f || dt > 1.0f) {
      prev_current_ = current_;
      return output_;
    }

    float err = angular_
        ? shortestAngularPath(target_, current_)
        : (target_ - current_);

    if (std::abs(err) <= gains_.acceptable_error) err = 0.0f;

    // ── Proportional
    const float p = gains_.kp * err;

    // ── Integral with conditional anti-windup (back-calculation)
    // Only integrate when output is NOT already saturated in the same direction
    // as the error. This prevents windup while still allowing recovery.
    const bool pos_sat = (output_ >= limits_.output_max && err > 0.0f);
    const bool neg_sat = (output_ <= limits_.output_min && err < 0.0f);
    if (!pos_sat && !neg_sat) {
      integral_ += gains_.ki * err * dt;
    }
    integral_ = std::clamp(integral_, limits_.integral_min, limits_.integral_max);

    // ── Derivative-on-measurement (no setpoint kick) with LP filter
    // D_filtered[k] = alpha * (-kd * d_meas/dt) + (1-alpha) * D_filtered[k-1]
    // where alpha = N*dt / (1 + N*dt)   (Tustin-equivalent first-order LP)
    const float N     = gains_.derivative_n;
    const float alpha = (N * dt) / (1.0f + N * dt);
    const float delta_meas = angular_
        ? shortestAngularPath(current_, prev_current_)
        : (current_ - prev_current_);
    const float dmeas = delta_meas / dt;
    deriv_filtered_   = alpha * (-gains_.kd * dmeas)
                      + (1.0f - alpha) * deriv_filtered_;
    prev_current_     = current_;

    // ── Sum and clamp
    output_ = std::clamp(p + integral_ + deriv_filtered_ + gains_.ko,
                         limits_.output_min, limits_.output_max);
    return output_;
  }

  float update() {
    const auto now = std::chrono::steady_clock::now();
    const double now_sec = std::chrono::duration<double>(now.time_since_epoch()).count();
    return update(now_sec);
  }

  // Convenience overloads (match original API)
  float update(float current)               { current_ = current; return update(); }
  float update(float current, float target) { target_ = target; return update(current); }

  void reset() {
    integral_       = 0.0f;
    deriv_filtered_ = 0.0f;
    output_         = 0.0f;
    prev_current_   = current_;
    has_time_       = false;
  }

  /// Reset dynamic state while priming output with feed-forward ko for bumpless resume.
  void resetBumpless() {
    integral_       = 0.0f;
    deriv_filtered_ = 0.0f;
    output_         = std::clamp(gains_.ko, limits_.output_min, limits_.output_max);
    prev_current_   = current_;
    has_time_       = false;
  }

  [[nodiscard]] const Gains&  gains()    const { return gains_; }
  [[nodiscard]] const Limits& limits()   const { return limits_; }
  [[nodiscard]] float         target()   const { return target_; }
  [[nodiscard]] float         current()  const { return current_; }
  [[nodiscard]] float         output()   const { return output_; }
  [[nodiscard]] float         integral() const { return integral_; }

  // ── Angular shortest path in (-180, 180]
  static float shortestAngularPath(float target, float current) noexcept {
    float v = std::fmod(target - current, 360.0f);
    if (v > 180.0f)   v -= 360.0f;
    if (v <= -180.0f) v += 360.0f;
    return v;
  }

 private:
  Gains  gains_{};
  Limits limits_{};

  float target_{0.0f};
  float current_{0.0f};
  float prev_current_{0.0f};
  float integral_{0.0f};
  float deriv_filtered_{0.0f};
  float output_{0.0f};
  bool  angular_{false};

  bool   has_time_{false};
  double prev_time_sec_{0.0};
};

}
