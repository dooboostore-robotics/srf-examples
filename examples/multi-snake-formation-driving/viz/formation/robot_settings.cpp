#include "formation/robot_settings.hpp"

#include <filesystem>
#include <utility>

#include "srf_engine/util/yaml.hpp"

namespace snake_formation {

using srf_engine::Json;
using srf_engine::msgs::Pose2D;

RobotSettings::RobotSettings(std::string file) : file_(std::move(file)), saved_(std::filesystem::exists(file_) ? srf_engine::yaml::load(file_) : Json::object()) {}

double RobotSettings::gap(const std::string& robot) const {
  const Json& gap = saved_[robot]["gap"];
  return gap.is_number() ? gap.as_double() : 0.2;
}

void RobotSettings::set_gap(const std::string& robot, double gap) {
  if (!saved_[robot].is_object()) saved_[robot] = Json::object();
  saved_[robot]["gap"] = gap;
  save();
}

std::optional<Pose2D> RobotSettings::home(const std::string& robot, std::uint64_t app) const {
  const Json& saved = saved_[robot];
  if (!saved["home"].is_object() || saved["app"].as_string() != "#" + std::to_string(app)) return std::nullopt;
  return Pose2D{saved["home"]["x"].as_double(), saved["home"]["y"].as_double(), saved["home"]["yaw"].as_double()};
}

void RobotSettings::set_home(const std::string& robot, std::uint64_t app, const Pose2D& home) {
  if (!saved_[robot].is_object()) saved_[robot] = Json::object();
  Json at = Json::object();
  at["x"] = home.x, at["y"] = home.y, at["yaw"] = home.theta;
  saved_[robot]["app"] = "#" + std::to_string(app);  // #: 숫자로 읽히면 끝자리를 잃는다
  saved_[robot]["home"] = std::move(at);
  save();
}

void RobotSettings::save() const {
  std::filesystem::create_directories(std::filesystem::path(file_).parent_path());
  srf_engine::yaml::save(saved_, file_, "The gap to the robot ahead (m) and the initial pose of every robot. The control room writes it and reads it when it starts");
}

}  // namespace snake_formation
