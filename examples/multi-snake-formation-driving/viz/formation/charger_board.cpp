#include "formation/charger_board.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/yaml.hpp"

namespace snake_formation {

ChargerBoard::ChargerBoard(const srf_engine::msgs::MapMarkers& markers, std::string file) : file_(std::move(file)) {
  const auto taken = std::filesystem::exists(file_) ? srf_engine::yaml::load(file_) : srf_engine::Json::object();
  for (const auto& marker : markers.markers) {
    if (marker.kind != "charger") continue;
    chargers_.push_back({marker.name, {marker.pose.position.x, marker.pose.position.y, srf_engine::math::yaw_of(marker.pose.orientation)}, taken[marker.name].as_string()});
  }
}

std::optional<Charger> ChargerBoard::take(const std::string& robot, const std::function<double(const srf_engine::msgs::Pose2D&)>& far) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto found = std::find_if(chargers_.begin(), chargers_.end(), [&robot](const Charger& c) { return c.robot == robot; });
  if (found == chargers_.end()) {
    double nearest = 0.0;
    for (auto charger = chargers_.begin(); charger != chargers_.end(); ++charger) {
      if (!charger->robot.empty()) continue;
      if (const double distance = far(charger->pose); found == chargers_.end() || distance < nearest) found = charger, nearest = distance;
    }
  }
  if (found == chargers_.end()) return std::nullopt;
  if (found->robot != robot) {
    found->robot = robot;
    save();
  }
  return *found;
}

void ChargerBoard::release(const std::string& robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = std::find_if(chargers_.begin(), chargers_.end(), [&robot](const Charger& c) { return c.robot == robot; });
  if (robot.empty() || found == chargers_.end()) return;
  found->robot.clear();
  save();
}

void ChargerBoard::save() const {
  auto taken = srf_engine::Json::object();
  for (const auto& charger : chargers_)
    if (!charger.robot.empty()) taken[charger.name] = charger.robot;
  std::filesystem::create_directories(std::filesystem::path(file_).parent_path());
  srf_engine::yaml::save(taken, file_, "Which robot is at which charger. The control room writes it and reads it when it starts");
}

std::vector<Charger> ChargerBoard::chargers() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return chargers_;
}

}  // namespace snake_formation
