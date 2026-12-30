#include "viz/qt/teleop/teleop_arms.hpp"

#include <QPainter>

#include <algorithm>
#include <array>
#include <cmath>

#include "srf_engine/math.hpp"
#include "srf_viz/core/i18n.hpp"

namespace openarm::qt {
namespace {

constexpr double kThere = 0.03;   // rad: 이만큼 가까우면 다 왔다
constexpr double kAxis = 0.09;    // m
constexpr int kPoints = 24;
constexpr std::array<const char*, 3> kAxes{"#ff6b6b", "#54d18c", "#6aa9ff"};

}  // namespace

TeleopArms::TeleopArms(srf_viz::qt::VizModel& viz, const PhoneTeleopModel& model, openarm_srf::viz::ArmMover& mover, const openarm_srf::ArmsConfig& arms, QWidget* parent) : model_(model), arms_(viz, mover, arms, parent) {
  arms_.view()->look_from(-3.14, 0.37, 1.38, QVector3D(0.0F, 0.0F, 0.42F));
  arms_.view()->add_overlay([this](QPainter& painter, const auto&) { draw(painter); });
}

// 관절마다 같은 빠르기로 가고 다 온 것은 선다: 노드가 그렇게 움직인다
std::vector<srf_engine::msgs::Vector3> TeleopArms::way(const PhoneTeleopModel::Phone& phone, const openarm_srf::viz::ArmHandle& arm) const {
  std::vector<srf_engine::msgs::Vector3> out;
  const auto now = arm.joints(arms_.now()), to = arm.joints(phone.target);
  if (!now || !to) return out;
  double most = 0.0;
  for (std::size_t i = 0; i < now->size(); ++i) most = std::max(most, std::abs((*to)[i] - (*now)[i]));
  if (most < kThere) return out;
  for (int k = 0; k <= kPoints; ++k) {
    auto q = *now;
    const double far = most * k / kPoints;
    for (std::size_t i = 0; i < q.size(); ++i) q[i] += std::clamp((*to)[i] - (*now)[i], -far, far);
    out.push_back(arm.hand(q));
  }
  return out;
}

void TeleopArms::refresh() {
  arms_.read();
  auto ghosts = arms_.ways().ghosts();
  for (const auto& phone : model_.phones()) {
    const auto arm = std::ranges::find(arms_.arms(), phone.controller, &openarm_srf::viz::ArmHandle::controller);
    if (arm != arms_.arms().end() && !way(phone, *arm).empty()) ghosts.push_back(arms_.ways().ghost(phone.target, phone.unreachable.empty() ? openarm_srf::viz::ArmWays::kGhost : openarm_srf::viz::ArmWays::kNoWay));
  }
  arms_.view()->set_ghosts(std::move(ghosts));
}

void TeleopArms::draw(QPainter& painter) {
  const auto eye = arms_.view()->eye(arms_.root());
  if (!eye) return;
  arms_.ways().draw(painter, *arms_.view(), arms_.root(), arms_.arms());
  for (const auto& phone : model_.phones()) {
    const auto arm = std::ranges::find(arms_.arms(), phone.controller, &openarm_srf::viz::ArmHandle::controller);
    if (arm == arms_.arms().end()) continue;
    arms_.view()->draw_way(painter, arms_.root(), way(phone, *arm), QColor(phone.unreachable.empty() ? openarm_srf::viz::ArmWays::kGhost : openarm_srf::viz::ArmWays::kNoWay), 3.0);
    if (const auto now = arm->joints(arms_.now()); now && phone.goal) draw_goal(painter, *eye, phone, arm->hand(*now));
  }
}

void TeleopArms::draw_goal(QPainter& painter, const srf_viz::qt::TipHandle::Eye& eye, const PhoneTeleopModel::Phone& phone, const srf_engine::msgs::Vector3& hand) const {
  const auto& p = phone.goal->position;
  const auto goal = eye.project({p.x, p.y, p.z}), from = eye.project(hand);
  if (!goal) return;
  const bool lost = !phone.unreachable.empty();
  const QColor color = lost ? QColor(openarm_srf::viz::ArmWays::kNoWay) : QColor(phone.side == "left" ? "#ffb347" : "#4fc3f7");
  if (from) {
    QPen dashes(color, 2.0, Qt::CustomDashLine);
    dashes.setDashPattern({2.5, 2.0});
    painter.setPen(dashes);
    painter.drawLine(*from, *goal);
  }
  for (std::size_t i = 0; i < kAxes.size(); ++i) {
    const auto axis = srf_engine::math::rotate(phone.goal->orientation, {i == 0 ? kAxis : 0.0, i == 1 ? kAxis : 0.0, i == 2 ? kAxis : 0.0});
    painter.setPen(QPen(QColor(kAxes[i]), 3.0));
    if (const auto end = eye.project({p.x + axis.x, p.y + axis.y, p.z + axis.z})) painter.drawLine(*goal, *end);
  }
  painter.setPen(Qt::NoPen);
  painter.setBrush(color);
  painter.drawEllipse(*goal, 8.0, 8.0);
  auto font = painter.font();
  font.setPixelSize(13);
  font.setWeight(QFont::DemiBold);
  painter.setFont(font);
  painter.setPen(color);
  const auto far = std::lround(100.0 * std::hypot(p.x - hand.x, p.y - hand.y, p.z - hand.z));
  painter.drawText(*goal + QPointF(14.0, -12.0), QString::fromStdString(srf_viz::i18n::text(lost ? "teleop.goal_no_way" : "teleop.goal", srf_viz::tr(("openarm-srf.arms." + phone.side).c_str()), std::to_string(far))));
}

}  // namespace openarm::qt
