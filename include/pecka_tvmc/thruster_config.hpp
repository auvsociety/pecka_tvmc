#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace pecka_tvmc {

struct PwmThrustMap {
  std::vector<float>   thrust;  // kgf, must be ascending
  std::vector<int32_t> pwm;     // µs

  /// Linear interpolation from physical thrust (kgf) → PWM µs.
  /// Input is clamped to [thrust.front(), thrust.back()].
  [[nodiscard]] int32_t thrustToPwm(float t) const noexcept;
};

struct ThrusterSpec {
  int   number_of_thrusters{6};
  float min_thrust{-100.0f};    // normalised units
  float max_thrust{100.0f};
  float full_thrust{100.0f};
  float deadband_pwm{25.0f};    // µs either side of neutral with no effect
  std::vector<std::string> thruster_types;
};

struct ThrustVectors {
  std::vector<float> surge;
  std::vector<float> sway;
  std::vector<float> heave;
  std::vector<float> roll;
  std::vector<float> pitch;
  std::vector<float> yaw;
};

struct ThrusterConfig {
  ThrusterSpec                        spec;
  ThrustVectors                       vectors;
  std::map<std::string, PwmThrustMap> thrust_maps;
  int32_t pwm_offset{0};
  int32_t pwm_neutral{1500};
  int32_t pwm_min{1100};
  int32_t pwm_max{1900};
};

/// Load config from JSON file at \p config_path.
/// Throws std::runtime_error on parse or validation failure.
ThrusterConfig loadThrusterConfig(const std::string& config_path);

/// Apply deadband: if |pwm - neutral| <= deadband_us return neutral,
/// else clamp to [pwm_min, pwm_max].
[[nodiscard]] int32_t applyDeadband(int32_t pwm, int32_t neutral,
                                    int32_t deadband_us,
                                    int32_t pwm_min, int32_t pwm_max) noexcept;

}
