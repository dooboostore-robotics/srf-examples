#pragma once
// One OpenMANIPULATOR-X as a leg: where its tip is for the four joint angles, and back. All lengths come from the URDF
#include <array>
#include <optional>
#include <string>

#include "srf_engine/urdf.hpp"

namespace chameleon {

inline constexpr std::array<const char*, 4> kLegs{"FL", "FR", "RL", "RR"};  // front left, front right, rear left, rear right
using Point = std::array<double, 3>;    // m, in base_link (the upper face of the upper plate)
using Angles = std::array<double, 4>;   // rad, joint1 … joint4

class Leg {
 public:
  Leg(const srf_engine::UrdfRobot& urdf, const std::string& name);  // throws std::runtime_error when the URDF has no such arm

  // The tip (X_foot_link, the end of the closed fingers) at this point, the hand as upright as the joints allow. Empty: out of reach
  [[nodiscard]] std::optional<Angles> solve(const Point& tip) const;
  [[nodiscard]] std::array<double, 3> beyond(const Point& tip) const;  // m: how far the body has to go in x and y until the leg reaches there, and both together. 0: it does
  [[nodiscard]] Point tip(const Angles& joints) const;
  [[nodiscard]] std::array<Point, 2> bones(const Angles& joints) const;  // joint3 and joint4
  [[nodiscard]] Point hand(const Angles& joints, double back, double beside, double front) const;  // a point of the hand: so far back from the tip to the wrist, to its side, and to its front
  [[nodiscard]] Angles lift(const Angles& joints) const;  // m/rad: how much higher the tip comes with each joint
  [[nodiscard]] Angles droop(const Angles& joints) const;  // N m: what the weight of the arm itself turns each joint down with, when it stands on nothing
  [[nodiscard]] std::array<double, 4> weight(const Angles& joints) const;  // N, and N m: where the weight of the arm is, x, y and z from the middle of the plate
  [[nodiscard]] Point at(double radius, double z, double toward = 0.7853982) const;  // the point this far from joint1. toward: rad, 0 out to the side … pi/2 straight ahead (the rear legs: back)

 private:
  [[nodiscard]] Point place(const Angles& joints, double lower, double hand) const;
  Point mount_{};        // link1 on the plate
  double yaw_ = 0.0;
  double axis_ = 0.0;    // joint1 in front of the middle of link1
  double shoulder_ = 0.0;  // joint2 above the plate
  double upper_ = 0.0, bend_ = 0.0;  // joint2 to joint3: length, and its angle above the horizontal at joint2 = 0
  double lower_ = 0.0, hand_ = 0.0;  // joint3 to joint4, joint4 to the tip
  std::array<std::array<double, 3>, 3> weights_{};     // of the parts after joint2, joint3 and joint4: N, and where its centre is: m forward, m up
  std::array<double, 2> still_{};  // N, of link1 and link2: they are at the mount and do not move
  std::array<std::array<double, 2>, 4> limits_{};
  static constexpr double kLowest = -0.40, kSlice = 0.01;  // m
  std::array<double, 61> furthest_{};  // m, from joint1, for each height of the tip against joint2
};

}  // namespace chameleon
