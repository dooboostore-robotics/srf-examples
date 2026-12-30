#include "nodes/control_room_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <utility>

#include "opencr_srf/battery_percent.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/qos.hpp"
#include "srf_map/map_io.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace snake_formation {

using srf_engine::Json;
using srf_engine::msgs::Pose2D;
namespace msgs = srf_engine::msgs;
namespace net = srf_engine::net;

namespace {
std::vector<std::uint8_t> read_file(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot read " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

bool percent(double value) { return value > 0.0 && value <= 100.0; }
}  // namespace

ControlRoomNode::ControlRoomNode(srf_engine::Context& context, const std::string& map_folder, const std::string& config_folder)
    : Node(context, "control_room"), map_folder_(map_folder), map_name_(std::filesystem::path(map_folder).filename().string()),
      grid_(srf_map::load_map(map_folder + "/map.yaml")), markers_(srf_map::load_markers(map_folder + "/markers.yaml")),
      leader_speed_(declare_parameter<double>("leader_speed", 70.0, percent)),    // 가장 빠른 속도의 몇 %
      waiting_speed_(declare_parameter<double>("waiting_speed", 40.0, percent)),  // 늦은 로봇이 있을 때의 선두
      navigate_(*this, srf_nav::NAVIGATE_TO_POSE_ACTION),
      back_up_(*this, srf_nav::BACKUP_ACTION),
      spin_(*this, srf_nav::SPIN_ACTION),
      formation_(grid_, markers_, config_folder, [this](std::uint64_t app) {
        return std::make_unique<NavigationDriver>(navigate_, back_up_, spin_, app, [this, app](double limit) {
          publish("speed_limit", srf_nav::SpeedLimit{.percentage = true, .speed_limit = limit}, srf_engine::QOS_DEFAULT, net::app_id(app));
        });
      }) {
  const auto hear = [this](bool is_static) {
    return [this, is_static](const msgs::TFMessage& message) {
      if (const auto from = net::message_origin(); from.remote()) robots_.hear(from.id, message, is_static, wall());
    };
  };
  subscribe<msgs::TFMessage>(srf_tf::TF_TOPIC_NAME, hear(false), srf_engine::QOS_TF);
  subscribe<msgs::TFMessage>(srf_tf::TF_STATIC_TOPIC_NAME, hear(true), srf_engine::QOS_TF_STATIC);
  subscribe<msgs::OccupancyGrid>("global_costmap/costmap", [this](const msgs::OccupancyGrid& costmap) {
    if (const auto from = net::message_origin(); from.remote()) formation_.see(from.id, costmap);
  }, srf_engine::QOS_LATCHED);
  subscribe<msgs::Bool>("hardware/e_stop", [this](const msgs::Bool& pressed) {
    if (const auto from = net::message_origin(); from.remote() && pressed.data) formation_.e_stop(from.id);
  }, srf_engine::QOS_LATCHED);
  subscribe<msgs::DiagnosticArray>("diagnostics", [this](const msgs::DiagnosticArray& message) {
    if (const auto from = net::message_origin(); from.remote()) hear_battery(from.id, message);
  }, srf_engine::QOS_DEFAULT);
  create_wall_timer(0.2, [this] { step(); });
  talk_ = std::thread([this] { talk(); });  // 맨 끝: 위에서 예외가 나면 도는 스레드가 남지 않게
}

ControlRoomNode::~ControlRoomNode() {
  shutdown();  // 멤버보다 먼저: 도는 콜백이 멤버를 쓴다
  closing_ = true;
  talk_.join();
}

void ControlRoomNode::hear_battery(std::uint64_t app, const msgs::DiagnosticArray& message) {
  for (const auto& status : message.status)
    for (const auto& [key, value] : status.values) {
      if (key != "battery") continue;  // opencr_srf 의 OpenCrNode 만 알린다
      const double percent = opencr_srf::battery_percent(std::strtod(value.c_str(), nullptr));
      std::lock_guard<std::mutex> lock(mutex_);
      if (status.level == 0 && std::isfinite(percent)) battery_[app] = percent;
      else battery_.erase(app);
      return;
    }
}

double ControlRoomNode::wall() const { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

void ControlRoomNode::step() {
  auto robots = robots_.robots(wall());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto& robot : robots) robot.has_map = has_map_.contains(robot.id);
  }
  formation_.step(robots, wall(), {leader_speed_.value(), waiting_speed_.value()});
}

Json ControlRoomNode::map() const {
  Json out = Json::object();
  out["name"] = map_name_;
  out["width"] = static_cast<int>(grid_.info.width), out["height"] = static_cast<int>(grid_.info.height), out["resolution"] = grid_.info.resolution;
  out["x"] = grid_.info.origin.position.x, out["y"] = grid_.info.origin.position.y;
  Json runs = Json::array();  // [값, 이어진 칸 수, …]: 지도는 거의 같은 값이 이어진다
  for (std::size_t i = 0; i < grid_.data.size();) {
    std::size_t end = i;
    while (end < grid_.data.size() && grid_.data[end] == grid_.data[i]) ++end;
    runs.push(static_cast<int>(grid_.data[i])), runs.push(static_cast<int>(end - i));
    i = end;
  }
  out["cells"] = std::move(runs);
  Json zones = Json::array();
  for (const auto& zone : markers_.zones) {
    Json item = Json::object(), polygon = Json::array();
    for (const auto& corner : srf_map::zone_footprint(zone)) {
      Json point = Json::array();
      point.push(corner.x), point.push(corner.y);
      polygon.push(std::move(point));
    }
    item["name"] = zone.name, item["kind"] = zone.kind, item["polygon"] = std::move(polygon);
    zones.push(std::move(item));
  }
  out["zones"] = std::move(zones);
  return out;
}

Json ControlRoomNode::status() const {
  Json out = formation_.status();
  Json errors = Json::object();
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& [app, error] : map_error_) errors[std::to_string(app)] = error;
  out["map_errors"] = std::move(errors);
  Json batteries = Json::object();
  for (const auto& [app, percent] : battery_) batteries[std::to_string(app)] = static_cast<int>(std::lround(percent));
  out["batteries"] = std::move(batteries);
  return out;
}

std::string ControlRoomNode::set_initial_pose(std::uint64_t app, const Pose2D& pose) {
  if (auto why = formation_.set_home(app, pose); !why.empty()) return why;
  msgs::PoseWithCovarianceStamped message;
  message.header.frame_id = "map";
  message.header.stamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
  message.pose.pose.position = {pose.x, pose.y, 0.0};
  message.pose.pose.orientation = srf_engine::math::from_yaw(pose.theta);
  message.pose.covariance[0] = message.pose.covariance[7] = 0.25, message.pose.covariance[35] = 0.0685;  // RViz 의 2D Pose Estimate 와 같다
  publish("initialpose", message, srf_engine::QOS_DEFAULT, net::app_id(app));
  std::lock_guard<std::mutex> lock(mutex_);
  clear_at_[app] = {wall() + 1.0, wall() + 2.0, wall() + 4.0};  // 자리를 잡는 데 걸리는 시간이 저마다 다르다
  return {};
}

void ControlRoomNode::give_map(std::uint64_t app) {
  const auto to = net::app_id(app);
  for (const char* file : {"map.yaml", "map.pgm", "map.id", "markers.yaml"}) {
    const auto reply = context().services().call<srf_map::PutMapFileRequest, srf_map::PutMapFileResponse>("map_catalog/put_map_file", {map_name_, file, read_file(map_folder_ + "/" + file)}, to);
    if (!reply.result) throw std::runtime_error(std::string(file) + ": " + reply.message);
  }
  srf_map::LoadMapRequest load;
  load.map_url = map_name_;
  const auto loaded = context().services().call<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", load, to);
  if (loaded.result != srf_map::LoadMapResponse::RESULT_SUCCESS) throw std::runtime_error("load_map: " + std::to_string(loaded.result));
}

// 자리를 잘못 알던 동안 찍힌 장애물은 제자리로 온 뒤의 라이다가 닿지 않아 남는다. 사람이 자리를 고쳐 주면 지운다 (nav2 의 서비스)
void ControlRoomNode::clear_costmap(std::uint64_t app) {
  const auto reply = context().services().call<msgs::TriggerRequest, msgs::TriggerResponse>("global_costmap/clear_entirely_global_costmap", {}, net::app_id(app));
  if (!reply.success) throw std::runtime_error(reply.message);
}

void ControlRoomNode::talk() {
  std::map<std::uint64_t, double> next_try;
  while (!closing_) {
    for (const auto& robot : robots_.robots(wall())) {
      if (closing_) break;
      bool needs_map = false, clear = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!has_map_.contains(robot.id) && formation_.knows(robot)) has_map_.insert(robot.id);  // 이 App 을 다시 켰다: 지도를 받고 자리도 잡은 로봇이다
        needs_map = !has_map_.contains(robot.id) && wall() >= next_try[robot.id];
        auto& times = clear_at_[robot.id];
        clear = !times.empty() && wall() >= times.front();
        if (clear) times.erase(times.begin());
      }
      if (clear) {
        try {
          clear_costmap(robot.id);
        } catch (const std::exception& error) {
          logger().warn("%s did not clear its costmap: %s", robot.name.c_str(), error.what());
        }
      }
      if (!needs_map) continue;
      next_try[robot.id] = wall() + 5.0;
      std::string why;
      try {
        give_map(robot.id);
      } catch (const std::exception& error) {
        why = error.what();
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (why.empty()) has_map_.insert(robot.id), map_error_.erase(robot.id);
      else map_error_[robot.id] = why;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
}

}  // namespace snake_formation
