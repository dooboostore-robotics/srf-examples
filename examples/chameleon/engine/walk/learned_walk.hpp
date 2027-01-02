#pragma once
// The walk that ml/rl_walk has learned: 25 times a second it is told what the chameleon knows, and says where the sixteen joints shall go. What each value means is at the top of ml/rl_walk/env.py
#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "engine/policy/policy_folder.hpp"
#include "engine/walk/leg.hpp"

namespace chameleon {

struct Known {
  double speed = 0.0;    // m/s, forward. 0: stand
  double heading = 0.0;  // rad, how far it is turned away from the way it shall go
  double roll = 0.0, pitch = 0.0;
  std::array<double, 3> turning{};                     // rad/s, in base_link
  std::array<Angles, 4> position{}, velocity{}, told{}, load{};  // rad, rad/s, the joint targets it said last, N m
  std::array<double, 2> board{};                       // A, left and right
  std::vector<double> heights;                         // m, learned_heights()
};

inline constexpr double kLearnedRate = 25.0;                            // Hz
inline constexpr double kLearnedSlowest = 0.08, kLearnedFastest = 0.25;  // m/s, CommandCfg.speed

[[nodiscard]] const PolicySpec& learned_spec();
[[nodiscard]] std::vector<float> learned_observation(const Known& known);
// at(x, y): how high the floor is there against the plate (m), x ahead and y to the left of the middle of the plate. Each square is as high as the highest in it, and one that nobody has seen as the floor is on the flat
[[nodiscard]] std::vector<double> learned_heights(const std::function<std::optional<double>(double, double)>& at);

}  // namespace chameleon
