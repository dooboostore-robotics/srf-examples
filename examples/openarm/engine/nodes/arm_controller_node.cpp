#include "engine/nodes/arm_controller_node.hpp"

#include <algorithm>
#include <cmath>

#include "openarm_srf/trajectory_check.hpp"

namespace openarm {

std::string ArmControllerNode::refusal(const srf_engine::msgs::control::FollowJointTrajectoryGoal& goal, const std::vector<double>& start) const {
  const auto now = device_.state();
  auto leaves = now;  // 가던 팔은 잰 자리가 아니라 앞의 길 위의 start 에서 떠난다: 한계 · 빠르기 · 0 초의 점은 거기서부터 본다
  for (std::size_t i = 0; i < start.size() && i < joints().size(); ++i)
    for (std::size_t k = 0; k < leaves.size(); ++k)
      if (device_.joints()[k].name == joints()[i] && std::isfinite(leaves[k].position)) leaves[k].position = start[i];  // 모르는 관절은 모르는 대로 거절된다
  if (auto why = openarm_srf::check_trajectory(goal, joints(), device_.joints(), leaves); !why.empty()) return why;
  srf_manipulation::Pose at;
  for (std::size_t i = 0; i < now.size(); ++i) at[device_.joints()[i].name] = now[i].position;
  std::vector<std::vector<double>> points;
  if (!start.empty()) {  // 충돌은 잰 자리에서 start 까지 가는 것도 본다
    auto& from = points.emplace_back();
    for (const auto& name : goal.trajectory.joint_names) from.push_back(start.at(static_cast<std::size_t>(std::find(joints().begin(), joints().end(), name) - joints().begin())));  // check_trajectory 가 이름을 다 봤다
  }
  for (const auto& point : goal.trajectory.points) points.push_back(point.positions);
  return check_.path(goal.trajectory.joint_names, points, at);
}

std::string ArmControllerNode::stopped() const {
  if (!device_.is_active()) return "the arms have no torque: the node openarm is not active";
  if (!device_.e_stop_level()) {
    if (!control().read_ok()) return "a motor is silent";  // 길 하나의 거절이 아니다: 폰은 거절되면 다시 보내므로, 케이블이 돌아온 순간 팔이 저절로 간다
    for (std::size_t i = 0; i < device_.joints().size(); ++i)  // 처진 관절이 있는 팔은 계획한 길로 가지 않는다
      if (std::find(joints().begin(), joints().end(), device_.joints()[i].name) != joints().end() && !device_.has_torque(i)) return device_.joints()[i].name + " has no torque";
    return {};
  }
  const auto why = device_.stopped_by();
  return why.empty() ? "the E-STOP is on" : "the arms stopped by themselves: " + why;
}

std::vector<double> ArmControllerNode::held(const std::vector<double>& measured) const {
  auto out = measured;
  const auto told = device_.held();
  for (std::size_t i = 0; i < device_.joints().size(); ++i) {
    const auto mine = std::find(joints().begin(), joints().end(), device_.joints()[i].name);
    if (mine != joints().end() && std::isfinite(told[i])) out[static_cast<std::size_t>(mine - joints().begin())] = told[i];
  }
  return out;
}

}  // namespace openarm