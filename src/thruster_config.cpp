#include "pecka_tvmc/thruster_config.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <sstream>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "pecka_tvmc/json.hpp" 

using json = nlohmann::json;

namespace pecka_tvmc {

// ── PwmThrustMap::thrustToPwm
int32_t PwmThrustMap::thrustToPwm(float t) const noexcept {
  if (thrust.empty()) return 1500;

  // Clamp to table range
  t = std::clamp(t, thrust.front(), thrust.back());

  // Binary search for lower bracket
  auto it = std::lower_bound(thrust.begin(), thrust.end(), t);
  if (it == thrust.end())   return pwm.back();
  if (it == thrust.begin()) return pwm.front();

  const size_t hi = static_cast<size_t>(it - thrust.begin());
  const size_t lo = hi - 1;

  const float dt = thrust[hi] - thrust[lo];
  if (dt < 1e-9f) return pwm[lo];

  const float alpha = (t - thrust[lo]) / dt;
  return static_cast<int32_t>(
      std::lround(static_cast<float>(pwm[lo]) +
                  alpha * static_cast<float>(pwm[hi] - pwm[lo])));
}

// ── applyDeadband
int32_t applyDeadband(int32_t pwm, int32_t neutral, int32_t deadband_us,
                      int32_t pwm_min, int32_t pwm_max) noexcept {
  if (std::abs(pwm - neutral) <= deadband_us) return neutral;
  return std::clamp(pwm, pwm_min, pwm_max);
}

// ── Simple CSV reader (pwm,thrust or thrust,pwm)
static bool parseLine(const std::string& line, int32_t& pwm, float& thr) {
  if (line.empty() || line[0] == '#') return false;
  std::istringstream ss(line);
  std::string a, b;
  if (!std::getline(ss, a, ',') || !std::getline(ss, b, ',')) return false;
  try {
    pwm = std::stoi(a);
    thr = std::stof(b);
    return true;
  } catch (...) { return false; }
}

// ── loadThrusterConfig
ThrusterConfig loadThrusterConfig(const std::string& config_path) {
  std::ifstream f(config_path);
  if (!f.is_open())
    throw std::runtime_error("pecka_tvmc: cannot open config: " + config_path);

  json j;
  try { j = json::parse(f); }
  catch (const std::exception& e) {
    throw std::runtime_error(
        std::string("pecka_tvmc: JSON parse error: ") + e.what());
  }

  auto require = [&](const char* key) {
    if (!j.contains(key))
      throw std::runtime_error(
          std::string("pecka_tvmc: missing '") + key + "' in config");
  };
  require("thrusterSpec");
  require("thrustVectors");
  require("pwmThrustMaps");

  ThrusterConfig cfg;

  // ── thrusterSpec
  const auto& spec = j.at("thrusterSpec");
  cfg.spec.number_of_thrusters = spec.at("noOfThrusters").get<int>();
  if (cfg.spec.number_of_thrusters <= 0)
    throw std::runtime_error("pecka_tvmc: noOfThrusters must be > 0");
  cfg.spec.min_thrust  = spec.at("minThrust").get<float>();
  cfg.spec.max_thrust  = spec.at("maxThrust").get<float>();
  cfg.spec.full_thrust = spec.at("fullThrust").get<float>();
  if (cfg.spec.full_thrust <= 0.0f)
    throw std::runtime_error("pecka_tvmc: fullThrust must be > 0");
  if (cfg.spec.min_thrust >= cfg.spec.max_thrust)
    throw std::runtime_error("pecka_tvmc: minThrust must be < maxThrust");
  cfg.spec.deadband_pwm = spec.value("deadbandPwm", 25.0f);
  for (auto& t : spec.at("thrustMaps"))
    cfg.spec.thruster_types.push_back(t.get<std::string>());
  if (cfg.spec.thruster_types.size() != static_cast<size_t>(cfg.spec.number_of_thrusters))
    throw std::runtime_error("pecka_tvmc: thrustMaps count must equal noOfThrusters");

  // ── global PWM parameters
  cfg.pwm_offset  = j.value("pwmOffset",  0);
  cfg.pwm_neutral = j.value("pwmNeutral", 1500);
  cfg.pwm_min     = j.value("pwmMin",     1100);
  cfg.pwm_max     = j.value("pwmMax",     1900);
  if (!(cfg.pwm_min < cfg.pwm_neutral && cfg.pwm_neutral < cfg.pwm_max))
    throw std::runtime_error("pecka_tvmc: expected pwmMin < pwmNeutral < pwmMax");

  // ── thrustVectors
  const auto& vecs = j.at("thrustVectors");
  cfg.vectors.surge = vecs.at("surge").get<std::vector<float>>();
  cfg.vectors.sway  = vecs.at("sway").get<std::vector<float>>();
  cfg.vectors.heave = vecs.at("heave").get<std::vector<float>>();
  cfg.vectors.roll  = vecs.at("roll").get<std::vector<float>>();
  cfg.vectors.pitch = vecs.at("pitch").get<std::vector<float>>();
  cfg.vectors.yaw   = vecs.at("yaw").get<std::vector<float>>();

  // Validate lengths
  const auto n = static_cast<size_t>(cfg.spec.number_of_thrusters);
  for (auto& [name, vec] : std::initializer_list<std::pair<const char*, const std::vector<float>&>>{
           {"surge", cfg.vectors.surge}, {"sway",  cfg.vectors.sway},
           {"heave", cfg.vectors.heave}, {"roll",  cfg.vectors.roll},
           {"pitch", cfg.vectors.pitch}, {"yaw",   cfg.vectors.yaw}}) {
    if (vec.size() != n)
      throw std::runtime_error(
          std::string("pecka_tvmc: thrustVector '") + name +
          "' length mismatch (expected " + std::to_string(n) +
          ", got " + std::to_string(vec.size()) + ")");
  }

  // ── pwmThrustMaps
  const std::string dir =
      config_path.substr(0, config_path.find_last_of("/\\") + 1);

  for (auto& [key, val] : j.at("pwmThrustMaps").items()) {
    std::string rel = val.get<std::string>();
    // Strip leading "./"
    if (rel.size() >= 2 && rel[0] == '.' && rel[1] == '/') rel = rel.substr(2);
    const std::string csv_path = dir + rel;

    std::ifstream csv(csv_path);
    if (!csv.is_open())
      throw std::runtime_error("pecka_tvmc: cannot open thrust map: " + csv_path);

    PwmThrustMap m;
    std::string line;
    while (std::getline(csv, line)) {
      int32_t p; float t;
      if (parseLine(line, p, t)) { m.pwm.push_back(p); m.thrust.push_back(t); }
    }
    if (m.thrust.empty())
      throw std::runtime_error("pecka_tvmc: empty thrust map: " + csv_path);

    // Ensure thrust is ascending (needed for binary search)
    if (!std::is_sorted(m.thrust.begin(), m.thrust.end())) {
      std::vector<size_t> idx(m.thrust.size());
      std::iota(idx.begin(), idx.end(), 0u);
      std::sort(idx.begin(), idx.end(),
                [&](size_t a, size_t b){ return m.thrust[a] < m.thrust[b]; });
      decltype(m.thrust) st; st.reserve(idx.size());
      decltype(m.pwm)    sp; sp.reserve(idx.size());
      for (auto i : idx) { st.push_back(m.thrust[i]); sp.push_back(m.pwm[i]); }
      m.thrust = std::move(st); m.pwm = std::move(sp);
    }
    cfg.thrust_maps[key] = std::move(m);
  }

  for (const auto& t : cfg.spec.thruster_types) {
    if (cfg.thrust_maps.find(t) == cfg.thrust_maps.end())
      throw std::runtime_error("pecka_tvmc: unknown thrustMap type '" + t + "'");
  }

  RCLCPP_INFO(rclcpp::get_logger("thruster_config"),
              "Loaded: %d thrusters, %zu thrust maps",
              cfg.spec.number_of_thrusters, cfg.thrust_maps.size());
  return cfg;
}

}  // namespace pecka_tvmc
