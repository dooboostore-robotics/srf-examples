#pragma once
// twin-meter 가 남긴 것 (artifacts/twin-meter/<날짜_시각>/) 을 시뮬에: world/world.yaml 의 세상, robot.urdf · guide.yaml 의 잰 몸
//   몸통의 모양 · 무게는 twin 이 모른다. 그것은 설정의 로봇을 그대로 쓰고, 잰 것 (바퀴 · 라이다 · 카메라의 자리, 화각) 만 바꿔 넣는다
#include <QDomDocument>
#include <QFile>
#include <QString>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "engine/app.hpp"
#include "realsense_srf/simulator/depth_model.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_engine/util/yaml.hpp"
#include "srf_simulator/config/world_config.hpp"

namespace twin_test {

namespace fs = std::filesystem;

// 잰 것이 모인 폴더에서 세상이 있는 것들의 이름 (나중 것부터: 이름이 날짜라 글자 차례가 시각 차례다)
inline std::vector<std::string> measured_worlds(const fs::path& folder) {
  std::vector<std::string> out;
  if (fs::is_directory(folder))
    for (const auto& entry : fs::directory_iterator(folder))
      if (fs::exists(entry.path() / "world" / "world.yaml")) out.push_back(entry.path().filename().string());
  std::sort(out.rbegin(), out.rend());
  return out;
}

class MeasuredBody {
 public:
  // 몸을 재지 않고 세상만 만든 것이면 nullopt
  static std::optional<MeasuredBody> load(const fs::path& folder) {
    if (!fs::exists(folder / "robot.urdf") || !fs::exists(folder / "guide.yaml")) return std::nullopt;
    MeasuredBody out;
    out.urdf_ = srf_engine::parse_urdf(read_file((folder / "robot.urdf").string()));
    const auto guide = srf_engine::yaml::load((folder / "guide.yaml").string());
    for (const auto& [name, one] : guide["measured"].as_object()) out.values_[name] = one["value"].as_double();
    return out;
  }

  [[nodiscard]] double wheel_radius() const { return 0.5 * (value("wheel_left") + value("wheel_right")); }
  [[nodiscard]] double wheel_separation() const { return value("separation"); }
  // 바퀴가 낸 가장 빠른 속도 (rad/s). 재지 않았으면 0. twin 이 시켜 본 만큼까지만 안다 (0.6 m/s)
  [[nodiscard]] double wheel_speed() const { return measured("speed_max") / wheel_radius(); }
  // 시뮬에 넣을 늦음 (s). 늦음이 없는 이 시뮬레이터에서도 twin 은 0.035 로 잰다 (메시지가 오는 틈 · 바퀴가 돌기 시작하는 때, 27 번의 가운데): 그만큼은 이미 들어 있다
  [[nodiscard]] double command_delay() const { return std::max(0.0, measured("delay") - 0.035); }

  // 설정의 로봇 (urdf) 에 잰 것을 넣은 URDF 를 file 에 적는다. lens = 카메라 렌즈의 link (z 가 앞)
  void write(const std::string& urdf, const srf_simulator::RobotConfig& robot, const std::string& lens, const std::string& file) const {
    QDomDocument document;
    if (!document.setContent(QByteArray::fromStdString(urdf))) throw std::runtime_error("로봇의 URDF 를 읽지 못했다");
    auto known = srf_engine::parse_urdf(urdf);
    const auto put = [&](const std::string& child, const srf_engine::msgs::Transform& at) {  // 뿌리에서 본 자리로
      const auto joint = std::find_if(known.joints.begin(), known.joints.end(), [&](const auto& one) { return one.child == child; });
      const auto origin = srf_engine::math::compose(srf_engine::math::inverse(place(known, joint->parent)), at);
      const auto rpy = srf_engine::math::to_rpy(origin.rotation);
      joint->xyz = {origin.translation.x, origin.translation.y, origin.translation.z}, joint->rpy = {rpy.roll, rpy.pitch, rpy.yaw};
      auto written = named(document, "joint", joint->name).firstChildElement("origin");
      written.setAttribute("xyz", three(joint->xyz)), written.setAttribute("rpy", three(joint->rpy));
    };
    for (const auto& [link, radius] : {std::pair{robot.left, value("wheel_left")}, std::pair{robot.right, value("wheel_right")}}) {
      auto at = place(known, link);
      const auto joint = std::find_if(known.joints.begin(), known.joints.end(), [&](const auto& one) { return one.child == link; });
      const auto measured = std::find_if(urdf_.joints.begin(), urdf_.joints.end(), [&](const auto& one) { return one.name == joint->name; });  // 관절의 이름은 감각 (joint_states) 으로 안다
      if (measured == urdf_.joints.end()) throw std::runtime_error("잰 몸에 바퀴 " + joint->name + " 이 없다: 다른 로봇을 잰 것이다");
      at.translation = {0.0, measured->xyz[1], radius};
      put(link, at);
      named(document, "link", link).firstChildElement("collision").firstChildElement("geometry").firstChildElement("cylinder").setAttribute("radius", radius);
    }
    auto lidar = place(urdf_, "base_scan");
    if (!values_.contains("lidar_z")) lidar.translation.z = place(known, robot.lidar->link).translation.z;  // 높이를 못 쟀다: 알던 값 그대로
    put(robot.lidar->link, lidar);
    // 렌즈가 잰 자리에 오게 카메라를 통째로 옮긴다
    std::string holder = lens;
    for (std::string up = parent(known, holder); up != robot.body.link && up != known.root; up = parent(known, up)) holder = up;
    const srf_engine::msgs::Transform optical{{}, srf_engine::math::from_rpy(-0.5 * std::numbers::pi, 0.0, -0.5 * std::numbers::pi)};
    const auto wanted = srf_engine::math::compose(place(urdf_, "camera_link"), optical);
    put(holder, srf_engine::math::compose(srf_engine::math::compose(wanted, srf_engine::math::inverse(place(known, lens))), place(known, holder)));
    std::ofstream out(file);
    if (!(out << document.toString(2).toStdString()).flush()) throw std::runtime_error(file + ": 쓰지 못했다");
  }

  // 잰 화각. twin 처럼 렌즈의 가운데를 영상의 가운데로 본다
  void see(realsense_srf::simulator::DepthModel& model) const {
    const auto focal = [](double fov, double pixels) { return 0.5 * pixels / std::tan(0.5 * fov); };
    model.color = {focal(value("fov_h"), 640.0), focal(value("fov_v"), 360.0), 320.0, 180.0};
    if (values_.contains("depth_fov")) model.depth.fx = model.depth.fy = focal(value("depth_fov"), 640.0), model.depth.cx = 320.0, model.depth.cy = 180.0;
  }

  // 잰 세상의 원점은 재기 시작한 때의 라이다다: 로봇을 그 자리에 세운다
  [[nodiscard]] srf_simulator::ObjectPose start() const {
    const auto at = place(urdf_, "base_scan");
    const auto out = srf_engine::math::inverse({{at.translation.x, at.translation.y, 0.0}, srf_engine::math::from_yaw(srf_engine::math::yaw_of(at.rotation))});
    return {out.translation.x, out.translation.y, 0.0, 0.0, 0.0, srf_engine::math::yaw_of(out.rotation)};
  }

 private:
  [[nodiscard]] double measured(const char* name) const { return values_.contains(name) ? values_.at(name) : 0.0; }
  [[nodiscard]] double value(const char* name) const {
    const auto found = values_.find(name);
    if (found == values_.end()) throw std::runtime_error(std::string("잰 몸에 ") + name + " 이 없다");
    return found->second;
  }
  static std::string parent(const srf_engine::UrdfRobot& robot, const std::string& link) {
    const auto up = std::find_if(robot.joints.begin(), robot.joints.end(), [&](const auto& one) { return one.child == link; });
    if (up == robot.joints.end()) throw std::runtime_error("URDF 에 link " + link + " 가 없다");
    return up->parent;
  }
  static srf_engine::msgs::Transform place(const srf_engine::UrdfRobot& robot, std::string link) {  // 뿌리에서 본 자리 (관절 0)
    srf_engine::msgs::Transform at;
    while (link != robot.root) {
      const auto up = std::find_if(robot.joints.begin(), robot.joints.end(), [&](const auto& one) { return one.child == link; });
      if (up == robot.joints.end()) throw std::runtime_error("URDF 에 link " + link + " 가 없다");
      at = srf_engine::math::compose({{up->xyz[0], up->xyz[1], up->xyz[2]}, srf_engine::math::from_rpy(up->rpy[0], up->rpy[1], up->rpy[2])}, at);
      link = up->parent;
    }
    return at;
  }
  static QDomElement named(const QDomDocument& document, const char* tag, const std::string& name) {
    for (auto one = document.documentElement().firstChildElement(tag); !one.isNull(); one = one.nextSiblingElement(tag))
      if (one.attribute("name").toStdString() == name) return one;
    throw std::runtime_error(std::string("URDF 에 ") + tag + " " + name + " 가 없다");
  }
  static QString three(const std::array<double, 3>& v) { return QStringLiteral("%1 %2 %3").arg(v[0], 0, 'f', 5).arg(v[1], 0, 'f', 5).arg(v[2], 0, 'f', 5); }

  srf_engine::UrdfRobot urdf_;
  std::map<std::string, double> values_;
};

}  // namespace twin_test
