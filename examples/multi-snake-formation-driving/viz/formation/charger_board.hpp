#pragma once
// 충전소마다 누가 쓰는가. 빈 곳을 물은 로봇에게 그 자리에서 맡겨 두 대가 같은 곳을 받지 않는다
//   바뀔 때마다 파일에 적고 켤 때 읽는다: 통제실을 다시 켜도 찬 충전소를 또 주지 않는다. 로봇은 이름으로 적는다 (App id 는 로봇을 켤 때마다 바뀐다)
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace snake_formation {

struct Charger {
  std::string name;
  srf_engine::msgs::Pose2D pose;
  std::string robot;  // 맡은 로봇 (비면 빈 곳)
};

class ChargerBoard {
 public:
  ChargerBoard(const srf_engine::msgs::MapMarkers& markers, std::string file);  // kind 가 charger 인 마커. file 을 못 읽으면 예외
  [[nodiscard]] std::optional<Charger> take(const std::string& robot, const std::function<double(const srf_engine::msgs::Pose2D&)>& far);  // far 가 가장 작은 빈 곳. 이미 맡은 로봇이면 그 충전소. 빈 곳이 없으면 nullopt
  void release(const std::string& robot);
  [[nodiscard]] std::vector<Charger> chargers() const;

 private:
  void save() const;  // mutex_ 를 쥐고 부른다. 못 적으면 예외

  const std::string file_;
  mutable std::mutex mutex_;
  std::vector<Charger> chargers_;
};

}  // namespace snake_formation
