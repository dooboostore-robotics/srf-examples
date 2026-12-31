#pragma once
// 두 팔의 자세를 고른다: 벨트 위에서 일하거나 물러나 있고, 벨트 · 물건을 뚫지 않는다
#include <optional>
#include <string>
#include <vector>

#include "dice.hpp"
#include "scene/thing.hpp"
#include "view/robot_figure.hpp"

namespace openarm_recycling::data_make {

class ArmPoses {
 public:
  using Joints = RobotFigure::Joints;
  using Poses = RobotFigure::Poses;

  ArmPoses(const RobotFigure& robot, const srf_engine::Json& config, double top) : robot_(robot), config_(config), top_(top) {}  // top: 벨트의 윗면 (m)

  // 두 팔의 자세: 기다리는 자세로 있거나 (config 의 waiting, 로봇마다), 벨트 위에서 일하거나 물러나 있다. looking = 그 팔의 손목 카메라가 벨트 (되도록 물건) 를 본다. 못 찾으면 비어 있다
  [[nodiscard]] std::optional<Joints> pose(const std::string& name, const srf_simulator::render::Pose& stands, const std::vector<Thing>& around, const std::string& looking, double wide, Dice& dice) const;  // wide: 벨트의 폭의 배율

 private:
  [[nodiscard]] bool clear(const Poses& poses, const std::string& side, const std::vector<Thing>& things, double wide) const;    // 벨트 · 물건을 뚫지 않는다
  [[nodiscard]] bool working(const Poses& poses, const std::string& side, double x, double wide) const;
  [[nodiscard]] bool resting(const Poses& poses, const std::string& side, double wide) const;
  [[nodiscard]] bool looks(const Poses& poses, const std::string& side, double x, const std::vector<Thing>& things, bool at_item, double wide) const;

  const RobotFigure& robot_;
  srf_engine::Json config_;
  double top_;
};

}  // namespace openarm_recycling::data_make
