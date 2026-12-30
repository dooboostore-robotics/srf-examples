#include "items/shapes/crusher.hpp"

#include <algorithm>
#include <cmath>

namespace openarm_recycling {

using srf_engine::Json;
using srf_simulator::Vec3f;

namespace {

constexpr double kPi = 3.14159265358979;
double zigzag(double x) { return 2.0 / kPi * std::asin(std::sin(x)); }  // 접힌 금은 둥글지 않고 뾰족하다

}  // namespace

Crusher Crusher::dents(const Json& values, double height, Dice& dice) {
  Crusher out;
  out.height_ = height;
  for (int i = 0, n = dice.count(values["dents"]); i < n; ++i) out.dents_.push_back({dice.angle(), dice.range(0.1, 0.9), dice.range(0.2, 0.8), dice.range(0.05, 0.25), dice.range(values["dent_depth"])});
  return out;
}

Crusher Crusher::crushed(const Json& values, double height, Dice& dice) {
  Crusher out = dents(values, height, dice);
  out.way_ = dice.angle(), out.phase_ = dice.angle();
  const auto way = dice.index(4);
  if (way == 0 || dice.chance(values.contains("stepped") ? values["stepped"].as_double() : 0.3)) out.flat_ = dice.range(values["flat"]);  // 통째로 밟혔다
  if (way == 1) out.flat_ = dice.range(values["flat"]), out.middle_ = dice.range(0.25, 0.75), out.spread_ = dice.range(0.1, 0.22);  // 손으로 쥐었다
  if (way == 2 || dice.chance(0.3)) out.shorten_ = dice.range(values["shorten"]), out.buckle_ = 0.35 * out.shorten_, out.folds_ = 2 + static_cast<int>(dice.index(4)), out.sides_ = static_cast<int>(dice.index(5));  // 위에서 밟혔다
  if (way == 3) out.fold_ = dice.range(values["fold"]), out.fold_at_ = dice.range(0.3, 0.7), out.flat_ = std::max(out.flat_, dice.range(0.2, 0.5)), out.spread_ = std::max(out.spread_, 0.3);  // 꺾였다
  if (values.contains("crinkle")) out.crinkle_ = dice.range(values["crinkle"]), out.wrinkles_.emplace(values["folds"], dice);
  return out;
}

Vec3f Crusher::operator()(Vec3f p) const {
  const double t = p[2] / height_, angle = std::atan2(p[1], p[0]);
  double r = std::hypot(p[0], p[1]);
  for (const auto& dent : dents_) {
    const double a = std::remainder(angle - dent.angle, 2.0 * kPi) / dent.wide, h = (t - dent.at) / dent.tall;
    r *= 1.0 - dent.depth * std::exp(-a * a - h * h);
  }
  r *= 1.0 + buckle_ * zigzag(2.0 * kPi * folds_ * t + sides_ * angle + phase_) * std::sin(kPi * std::clamp(t, 0.0, 1.0));  // 위아래 테는 버틴다
  if (wrinkles_) r *= 1.0 + crinkle_ * (*wrinkles_)(3.0 * p[0] / height_, 3.0 * p[1] / height_, 3.0 * t) * std::sin(kPi * std::clamp(t, 0.0, 1.0));
  const double h = (t - middle_) / spread_, press = flat_ * (spread_ >= 1.0 ? 1.0 : std::exp(-h * h));
  double u = r * std::cos(angle - way_) * (1.0 - press), z = p[2] * (1.0 - shorten_);
  const double v = r * std::sin(angle - way_) * (1.0 + 0.35 * press);
  if (fold_ != 0.0) {  // 꺾인 데 위를 돌린다. 가까이서는 조금씩
    const double at = fold_at_ * height_ * (1.0 - shorten_), turn = fold_ * std::clamp((z - at) / (0.15 * height_) + 0.5, 0.0, 1.0);
    const double du = u, dz = z - at;
    u = du * std::cos(turn) + dz * std::sin(turn), z = at - du * std::sin(turn) + dz * std::cos(turn);
  }
  return {u * std::cos(way_) - v * std::sin(way_), u * std::sin(way_) + v * std::cos(way_), z};
}

}  // namespace openarm_recycling
