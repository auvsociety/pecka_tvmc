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

  void setGains(const Gains& g)  { gains_  = g; reset(); }
  void setLimits(const Limits& l){ limits_ = l; reset(); }
  void setAngular(bool a)        { angular_ = a; }
  void setTarget(float t)        { target_ = t; }
  void setCurrent(float c)       { current_ = c; }

  float update() {
    using Clock = std::chrono::steady_clock;
    const auto now = Clock::now();
    const float dt = std::chrono::duration<float>(now - prev_time_).count();
    prev_time_ = now;

    if (dt <= 0.0f || dt > 1.0f) return output_;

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
    const float dmeas = (current_ - prev_current_) / dt;
    deriv_filtered_   = alpha * (-gains_.kd * dmeas)
                      + (1.0f - alpha) * deriv_filtered_;
    prev_current_     = current_;

    // ── Sum and clamp
    output_ = std::clamp(p + integral_ + deriv_filtered_ + gains_.ko,
                         limits_.output_min, limits_.output_max);
    return output_;
  }

  // Convenience overloads (match original API)
  float update(float current)               { current_ = current; return update(); }
  float update(float current, float target) { target_ = target; return update(current); }

  void reset() {
    integral_       = 0.0f;
    deriv_filtered_ = 0.0f;
    output_         = 0.0f;
    prev_current_   = current_;
    prev_time_      = std::chrono::steady_clock::now();
  }

  [[nodiscard]] float output()   const { return output_; }
  [[nodiscard]] float integral() const { return integral_; }

  // ── Angular shortest path
  static float shortestAngularPath(float target, float current) noexcept {
    float v = std::fmod(target - current + 360.0f, 360.0f);
    if (v > 180.0f) v -= 360.0f;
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

  std::chrono::steady_clock::time_point prev_time_{std::chrono::steady_clock::now()};
};

}
