#pragma once
// 통제실이 로봇마다 적어 두는 것: 앞 로봇과의 간격 (이름으로), 처음 자리 (그 로봇을 다시 켜면 잊는다: 자리를 다시 찍어야 한다)
//   바뀔 때마다 파일에 적고 켤 때 읽는다
#include <cstdint>
#include <optional>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_engine/util/json.hpp"

namespace snake_formation {

class RobotSettings {
 public:
  explicit RobotSettings(std::string file);  // 못 읽으면 예외
  [[nodiscard]] double gap(const std::string& robot) const;  // m: 앞 로봇의 뒤끝에서 내 앞끝까지. 처음은 0.2
  void set_gap(const std::string& robot, double gap);        // 못 적으면 예외
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> home(const std::string& robot, std::uint64_t app) const;
  void set_home(const std::string& robot, std::uint64_t app, const srf_engine::msgs::Pose2D& home);

 private:
  void save() const;

  const std::string file_;
  srf_engine::Json saved_;
};

}  // namespace snake_formation
