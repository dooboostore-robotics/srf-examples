#pragma once
// Do the legs touch each other or the body? The collision shapes of the URDF, and the pairs that may touch in the SRDF
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include "engine/walk/climb.hpp"
#include "srf_manipulation/self_collision.hpp"

namespace chameleon {

inline constexpr std::array<double, 2> kToBody{0.005, 0.01}, kBetweenLegs{0.01, 0.025};  // m: so near they may come at all, and when it plans: a foot comes down 1 to 2 cm beside its place

inline Climb::Apart legs_apart(const std::string& urdf, const std::map<std::string, std::string>& packages) {  // throws std::runtime_error when a file is missing
  const auto path = packages.at("chameleon_description") + "/srdf/chameleon.srdf";
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot read " + path);
  std::stringstream srdf;
  srdf << file.rdbuf();
  const auto shape = srf_engine::parse_urdf(urdf);
  std::array<std::shared_ptr<const srf_manipulation::SelfCollision>, 2> body;
  for (const std::size_t strict : {0u, 1u}) {
    srf_manipulation::SelfPadding gaps{kToBody[strict], {}};
    for (const auto& one : shape.links)
      for (const auto& other : shape.links)
        if (const auto a = one.name.substr(0, 3), b = other.name.substr(0, 3); a < b && a[2] == '_' && b[2] == '_') gaps.pairs[{one.name, other.name}] = kBetweenLegs[strict];
    body[strict] = std::make_shared<const srf_manipulation::SelfCollision>(urdf, srdf.str(), packages, gaps);
  }
  const auto pose = [](const std::array<Angles, 4>& joints) {
    srf_manipulation::Pose out;
    for (std::size_t leg = 0; leg < 4; ++leg)
      for (std::size_t i = 0; i < 4; ++i) out[std::string(kLegs[leg]) + "_joint" + std::to_string(i + 1)] = joints[leg][i];
    return out;
  };
  const auto none = pose({{{0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}}});
  const std::array<srf_manipulation::SelfCollision::Watch, 2> standing{{{*body[0], none, 0.0}, {*body[1], none, 0.0}}};
  return [body, pose, standing](const std::array<Angles, 4>& joints, bool strict) {
    auto now = standing[strict];
    return now.step(pose(joints)).empty();
  };
}

}  // namespace chameleon
