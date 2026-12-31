#include "robot/arm_poses.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"

namespace openarm_recycling::data_make {

using srf_engine::Json;
using srf_simulator::render::Pose;
using srf_simulator::render::Vec3;

namespace {

bool within(double value, const Json& pair) { return value >= pair.as_array().at(0).as_double() && value <= pair.as_array().at(1).as_double(); }

std::string link_of(const std::string& side, const std::string& name) { return "openarm_" + side + "_" + name; }

const std::vector<std::string> kArm{"link3", "link4", "link5", "link6", "link7", "hand", "hand_tcp"};

}  // namespace

std::optional<ArmPoses::Joints> ArmPoses::pose(const std::string& name, const Pose& stands, const std::vector<Thing>& around, const std::string& looking, double wide, Dice& dice) const {
  // 벨트의 어느 쪽에 섰든 같은 숫자로 보게 +y 쪽에 벨트가 오는 자리로 돌린다. 몸이 비스듬히 선 것은 그대로 남는다
  const Pose facing = Pose::yaw(stands.r[1][0] > 0.0 ? 0.0 : srf_engine::math::kPi);
  const Json& waiting = config_["waiting"];
  const Pose base = facing * stands;
  auto things = around;
  for (auto& thing : things) thing.center = facing.rotate(thing.center), thing.axis = facing.rotate(thing.axis);
  Joints out;
  for (const std::string side : {"left", "right"}) {
    const bool eye = side == looking, work = dice.chance(config_["working"]), at_item = dice.chance(config_["at_item"]), waits = dice.chance(waiting["chance"]);
    bool found = false;
    for (int attempt = 0; attempt < static_cast<int>(config_["attempts"].as_int()) && !found; ++attempt) {
      Joints arm = out;
      for (const auto& joint : robot_.urdf().joints)
        if (joint.movable() && joint.name.starts_with(link_of(side, ""))) arm[joint.name] = dice.range(joint.lower, joint.upper);
      if (waits) {
        const double off = waiting["off"].as_double();
        const auto& at = waiting["poses"][name][side].as_array();
        for (std::size_t j = 0; j < at.size(); ++j) arm[link_of(side, "joint" + std::to_string(j + 1))] = at[j].as_double() + dice.range(-off, off);
      }
      arm[link_of(side, "finger_joint2")] = arm[link_of(side, "finger_joint1")];  // 두 손가락은 같이 움직인다
      const Poses poses = robot_.links(base, arm);
      if (!clear(poses, side, things, wide)) continue;
      found = waits || (eye ? looks(poses, side, base.t.x, things, at_item, wide) : work ? working(poses, side, base.t.x, wide) : resting(poses, side, wide));
      if (found && !out.empty()) {  // 두 손이 겹치지 않는다
        const Vec3 a = poses.at(link_of("left", "hand")).t, b = poses.at(link_of("right", "hand")).t;
        found = std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) > config_["hands_apart"].as_double();
      }
      if (found) out = std::move(arm);
    }
    if (!found) return std::nullopt;
  }
  return out;
}

bool ArmPoses::clear(const Poses& poses, const std::string& side, const std::vector<Thing>& things, double wide) const {
  const Json& belt = config_["belt"];
  const double edge = wide * belt["edge"].as_double(), gap = belt["gap"].as_double(), touch = config_["touch"].as_double();
  for (const auto& name : kArm) {
    const Vec3 p = poses.at(link_of(side, name)).t;
    if (p.y > edge && p.z < top_ + (name == "hand_tcp" ? 0.02 : gap)) return false;
    if (name != "hand" && name != "hand_tcp") continue;
    for (const auto& thing : things) {
      const Vec3 d{p.x - thing.center.x, p.y - thing.center.y, p.z - thing.center.z};
      const double along = std::clamp(d.x * thing.axis.x + d.y * thing.axis.y + d.z * thing.axis.z, -thing.height / 2, thing.height / 2);
      if (std::hypot(d.x - along * thing.axis.x, d.y - along * thing.axis.y, d.z - along * thing.axis.z) < thing.radius + touch) return false;
    }
  }
  return true;
}

bool ArmPoses::working(const Poses& poses, const std::string& side, double x, double wide) const {
  const Vec3 tip = poses.at(link_of(side, "hand_tcp")).t;
  const Json& work = config_["work"];
  return within(tip.x - x, work["x"]) && within(tip.y / wide, work["y"]) && within(tip.z, work["z"]);
}

bool ArmPoses::resting(const Poses& poses, const std::string& side, double wide) const {
  return std::all_of(kArm.begin(), kArm.end(), [&](const std::string& name) { return poses.at(link_of(side, name)).t.y < wide * config_["belt"]["edge"].as_double(); });
}

bool ArmPoses::looks(const Poses& poses, const std::string& side, double x, const std::vector<Thing>& things, bool at_item, double wide) const {
  const Pose& camera = poses.at(link_of(side, "camera_link"));
  const Vec3 ahead = camera.rotate({1, 0, 0});
  const Json& look = config_["look"];
  if (ahead.z > -look["down"].as_double()) return false;
  const double distance = (camera.t.z - top_) / -ahead.z;
  const Vec3 seen{camera.t.x + ahead.x * distance, camera.t.y + ahead.y * distance, 0.0};
  if (!within(distance, look["distance"]) || !within(seen.x - x, look["x"]) || !within(seen.y / wide, look["y"])) return false;
  const auto reachable = [&](const Thing& t) { return within(t.center.x - x, look["x"]) && within(t.center.y / wide, look["y"]); };
  return !at_item || std::none_of(things.begin(), things.end(), reachable) || std::any_of(things.begin(), things.end(), [&](const Thing& t) { return std::hypot(t.center.x - seen.x, t.center.y - seen.y) < look["near"].as_double(); });
}

}  // namespace openarm_recycling::data_make
