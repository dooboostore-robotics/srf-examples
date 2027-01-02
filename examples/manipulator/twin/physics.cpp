#include "twin/physics.hpp"

#include <cstdio>
#include <regex>
#include <stdexcept>

namespace manipulator::twin {

namespace {
constexpr const char *kRobot = "arm";  // configs/simulator/robots 의 파일 이름
constexpr std::array<const char*, 4> kMoved{"link2", "link3", "link4", "link5"};  // joint1 … joint4 가 움직이는 link
constexpr std::array<const char*, 2> kArmLinks{"link3", "link4"};
constexpr std::array<const char*, 5> kGripperLinks{"link5", "wrist_bracket", "camera_link", "gripper_left_link", "gripper_right_link"};

double urdf_mass(const std::string& urdf, const std::string& link) {  // kg. 엔진의 URDF 읽기는 무게를 안 담는다
  const auto at = urdf.find("<link name=\"" + link + "\"");
  const auto end = urdf.find("</link>", at);
  std::smatch found;
  const std::string body = at == std::string::npos ? std::string() : urdf.substr(at, end - at);
  if (!std::regex_search(body, found, std::regex("<mass\\s+value=\"([^\"]+)\""))) throw std::runtime_error("URDF 의 " + link + " 에 무게가 없다");
  return std::stod(found[1]);
}
}  // namespace

Values typical() {
  Values out;
  for (const auto& p : kPhysics) out.push_back(p.typical);
  return out;
}

srf_simulator::PhysicsConfig to_config(const Values& v, const std::string& urdf) {
  srf_simulator::PhysicsConfig out;
  auto& links = out.robot_links[kRobot];
  for (std::size_t i = 0; i < kMoved.size(); ++i) {
    auto& link = links[kMoved[i]];
    link.motor_gain = v.at(kGain1 + i), link.joint_friction = v.at(kFriction1 + i), link.joint_damping = v.at(kDamping1 + i), link.encoder_offset = v.at(kZero1 + i);
  }
  for (const char* name : kArmLinks) links[name].mass = urdf_mass(urdf, name) * v.at(kArmMass);
  for (const char* name : kGripperLinks) links[name].mass = urdf_mass(urdf, name) * v.at(kGripperMass);
  auto& robot = out.robots[kRobot];
  robot.current_ratio = v.at(kCurrentRatio), robot.command_delay = v.at(kCommandDelay), robot.status_delay = v.at(kStatusDelay);
  return out;
}

Values from_config(const srf_simulator::PhysicsConfig& config, const std::string& urdf) {
  Values out = typical();
  if (const auto links = config.robot_links.find(kRobot); links != config.robot_links.end()) {
    const auto take = [&](const char* name, auto field, std::size_t into, double by = 1.0) {
      if (const auto link = links->second.find(name); link != links->second.end() && link->second.*field) out[into] = *(link->second.*field) / by;
    };
    using Link = srf_simulator::LinkConfig;
    for (std::size_t i = 0; i < kMoved.size(); ++i)
      take(kMoved[i], &Link::motor_gain, kGain1 + i), take(kMoved[i], &Link::joint_friction, kFriction1 + i), take(kMoved[i], &Link::joint_damping, kDamping1 + i), take(kMoved[i], &Link::encoder_offset, kZero1 + i);
    take(kArmLinks[0], &Link::mass, kArmMass, urdf_mass(urdf, kArmLinks[0])), take(kGripperLinks[0], &Link::mass, kGripperMass, urdf_mass(urdf, kGripperLinks[0]));
  }
  if (const auto robot = config.robots.find(kRobot); robot != config.robots.end()) {
    const auto& p = robot->second;
    out[kCurrentRatio] = p.current_ratio.value_or(out[kCurrentRatio]), out[kCommandDelay] = p.command_delay.value_or(out[kCommandDelay]), out[kStatusDelay] = p.status_delay.value_or(out[kStatusDelay]);
  }
  return out;
}

}  // namespace manipulator::twin
