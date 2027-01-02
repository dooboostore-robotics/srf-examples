#include "engine/walk/learned_walk.hpp"

#include <algorithm>
#include <cmath>

namespace chameleon {
namespace {
constexpr int kAlong = 21, kAside = 15;                                   // HeightsCfg in ml/rl_walk/env_cfg.py
constexpr double kAhead = -0.4, kRight = -0.35, kSquare = 0.05, kLow = -0.45, kHigh = 0.20, kPlate = 0.1235;  // m
}  // namespace

const PolicySpec& learned_spec() {
  static const PolicySpec spec = [] {
    PolicySpec out{"walk", kLearnedRate,
                   {{"command", 1, "m/s"}, {"heading", 1, "rad"}, {"gravity", 3}, {"turning", 3, "rad/s"}, {"joint_position", 16, "rad"}, {"joint_velocity", 16, "rad/s"}, {"previous_action", 16, "rad"}, {"load", 16, "N m"}, {"board", 2, "A"}, {"heights", kAlong * kAside, "m"}},
                   {}};
    for (const std::string leg : kLegs)
      for (int i = 1; i <= 4; ++i) out.actions.push_back({leg + "_joint" + std::to_string(i), 1, "rad"});
    return out;
  }();
  return spec;
}

std::vector<float> learned_observation(const Known& known) {
  std::vector<float> out;
  const auto add = [&](const auto& values) {
    for (const double value : values) out.push_back(static_cast<float>(value));
  };
  add(std::array{known.speed, known.heading, std::sin(known.pitch), -std::sin(known.roll) * std::cos(known.pitch), -std::cos(known.roll) * std::cos(known.pitch)}), add(known.turning);
  for (const auto* joints : {&known.position, &known.velocity, &known.told, &known.load})
    for (const auto& leg : *joints) add(leg);
  add(known.board), add(known.heights);
  return out;
}

std::vector<double> learned_heights(const std::function<std::optional<double>(double, double)>& at) {
  std::vector<double> out;
  for (int i = 0; i < kAlong; ++i)
    for (int k = 0; k < kAside; ++k) {
      std::optional<double> most;
      for (double dx = -0.02; dx < 0.021; dx += 0.01)
        for (double dy = -0.02; dy < 0.021; dy += 0.01)
          if (const auto z = at(kAhead + i * kSquare + dx, kRight + k * kSquare + dy); z && (!most || *z > *most)) most = z;
      out.push_back(std::clamp(most.value_or(-kPlate), kLow, kHigh));
    }
  return out;
}

}  // namespace chameleon
