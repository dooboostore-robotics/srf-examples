#include "engine/walk/leg.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace chameleon {

Leg::Leg(const srf_engine::UrdfRobot& urdf, const std::string& name) {
  const auto joint = [&](const std::string& part) -> const srf_engine::UrdfJoint& {
    const auto found = std::find_if(urdf.joints.begin(), urdf.joints.end(), [&](const auto& one) { return one.name == name + "_" + part; });
    if (found == urdf.joints.end()) throw std::runtime_error("the URDF has no joint " + name + "_" + part);
    return *found;
  };
  mount_ = joint("mount").xyz, yaw_ = joint("mount").rpy[2];
  axis_ = joint("joint1").xyz[0];
  shoulder_ = joint("joint1").xyz[2] + joint("joint2").xyz[2];
  const auto& elbow = joint("joint3").xyz;
  upper_ = std::hypot(elbow[0], elbow[2]), bend_ = std::atan2(elbow[2], elbow[0]);
  lower_ = joint("joint4").xyz[0], hand_ = joint("foot_joint").xyz[0];
  for (std::size_t i = 0; i < 3; ++i) {  // the fingers weigh 2 g
    const auto* link = urdf.find_link(name + "_link" + std::to_string(i + 3));
    if (link == nullptr) throw std::runtime_error("the URDF has no link " + name + "_link" + std::to_string(i + 3));
    weights_[i] = {link->mass * 9.81, link->center_of_mass[0], link->center_of_mass[2]};
  }
  for (std::size_t i = 0; i < 4; ++i) limits_[i] = {joint("joint" + std::to_string(i + 1)).lower, joint("joint" + std::to_string(i + 1)).upper};
}

std::optional<Angles> Leg::solve(const Point& tip) const {
  const double dx = tip[0] - mount_[0], dy = tip[1] - mount_[1], c = std::cos(yaw_), s = std::sin(yaw_);
  const double u = c * dx + s * dy - axis_, v = -s * dx + c * dy;
  const double r = std::hypot(u, v), z = tip[2] - mount_[2] - shoulder_;
  for (int step = 0; step <= 180; ++step) {  // the hand straight down first, then half a degree more to either side: fine enough that the joints do not jump
    const double pitch = (90.0 + (step % 2 ? 0.25 : -0.25) * (step + step % 2)) * std::numbers::pi / 180.0;
    const double wx = r - hand_ * std::cos(pitch), wz = z + hand_ * std::sin(pitch), reach = std::hypot(wx, wz);
    if (reach >= upper_ + lower_ || reach <= std::abs(upper_ - lower_)) continue;
    const double up = std::atan2(wz, wx) + std::acos((upper_ * upper_ + reach * reach - lower_ * lower_) / (2.0 * upper_ * reach));  // the elbow above
    const double down = -std::atan2(wz - upper_ * std::sin(up), wx - upper_ * std::cos(up));
    const Angles out{std::atan2(v, u), bend_ - up, down - (bend_ - up), pitch - down};
    bool inside = true;
    for (std::size_t i = 0; i < 4; ++i) inside = inside && out[i] >= limits_[i][0] && out[i] <= limits_[i][1];
    if (inside) return out;
  }
  return std::nullopt;
}

Point Leg::tip(const Angles& q) const {
  const double up = bend_ - q[1], down = q[1] + q[2], pitch = down + q[3];
  const double r = upper_ * std::cos(up) + lower_ * std::cos(down) + hand_ * std::cos(pitch);
  const double z = upper_ * std::sin(up) - lower_ * std::sin(down) - hand_ * std::sin(pitch);
  const double u = axis_ + r * std::cos(q[0]), v = r * std::sin(q[0]);
  return {mount_[0] + std::cos(yaw_) * u - std::sin(yaw_) * v, mount_[1] + std::sin(yaw_) * u + std::cos(yaw_) * v, mount_[2] + shoulder_ + z};
}

Angles Leg::lift(const Angles& q) const {
  const double up = bend_ - q[1], down = q[1] + q[2], pitch = down + q[3];
  const double hand = -hand_ * std::cos(pitch), lower = hand - lower_ * std::cos(down);
  return {0.0, lower - upper_ * std::cos(up), lower, hand};
}

Angles Leg::droop(const Angles& q) const {
  const double down = q[1] + q[2], pitch = down + q[3], elbow = upper_ * std::cos(bend_ - q[1]), wrist = elbow + lower_ * std::cos(down);
  const auto ahead = [this](std::size_t part, double angle) { return weights_[part][1] * std::cos(angle) + weights_[part][2] * std::sin(angle); };
  const double upper = ahead(0, q[1]), lower = elbow + ahead(1, down), hand = wrist + ahead(2, pitch);  // m, in front of joint2
  return {0.0, weights_[0][0] * upper + weights_[1][0] * lower + weights_[2][0] * hand, weights_[1][0] * (lower - elbow) + weights_[2][0] * (hand - elbow), weights_[2][0] * (hand - wrist)};
}

Point Leg::at(double radius, double z, double toward) const {
  return {mount_[0] + axis_ * std::cos(yaw_) + std::copysign(radius * std::sin(toward), mount_[0]), mount_[1] + axis_ * std::sin(yaw_) + std::copysign(radius * std::cos(toward), mount_[1]), z};
}

}  // namespace chameleon
