#include "formation_web_plugin.hpp"

#include <cstdlib>
#include <string>

#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace snake_formation {

using srf_engine::Json;

namespace {
Json told(const std::string& why) {
  Json out = Json::object();
  out["ok"] = why.empty(), out["error"] = why;
  return out;
}

std::uint64_t app_of(const Json& params) { return std::strtoull(params["app"].as_string().c_str(), nullptr, 10); }
}  // namespace

FormationWebPlugin::FormationWebPlugin(ControlRoomNode& room)
    : VizWebPlugin({"formation", srf_engine::i18n::english("multi-snake-formation-driving.web.formation"), "/multi_snake_formation_driving.js"}), room_(room) {}

void FormationWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  const auto add = [&rpc = host.rpc()](const char* name, auto handler) {
    rpc.add(name, [handler](const Json& params, const srf_viz::web::WebRpc::Notify&) { return handler(params); });
  };
  // The map shows what every robot sees, not only the Apps chosen at the top right
  using srf_engine::net::Kind;
  host.add_topic({"tf", Kind::TF, srf_engine::QOS_TF, true});
  host.add_topic({"tf_static", Kind::TF, srf_engine::QOS_TF_STATIC, true});
  host.add_topic({"scan", Kind::Scan, srf_engine::QOS_SENSOR_DATA, true});
  for (const char* costmap : {"global_costmap/costmap", "local_costmap/costmap"}) host.add_topic({costmap, Kind::Grid, srf_engine::QOS_LATCHED, true});
  add("formation/map", [this](const Json&) { return room_.map(); });
  add("formation/status", [this](const Json&) { return room_.status(); });
  add("formation/start", [this](const Json&) { return told(room_.formation().start()); });
  add("formation/stop", [this](const Json&) { return told(room_.formation().stop()); });
  add("formation/home", [this](const Json&) { return told(room_.formation().go_home()); });
  add("formation/number", [this](const Json& p) { return told(room_.formation().set_number(app_of(p), static_cast<int>(p["number"].as_int()))); });
  add("formation/gap", [this](const Json& p) { return told(room_.formation().set_gap(app_of(p), p["gap"].as_double())); });
  add("formation/go_to", [this](const Json& p) { return told(room_.formation().go_to(app_of(p), {p["x"].as_double(), p["y"].as_double(), 0.0}, p["heading"].is_number() ? std::optional(p["heading"].as_double()) : std::nullopt)); });
  add("formation/go_by_itself", [this](const Json& p) { return told(room_.formation().go_by_itself(app_of(p))); });
  add("formation/initial_pose", [this](const Json& p) { return told(room_.set_initial_pose(app_of(p), {p["x"].as_double(), p["y"].as_double(), p["yaw"].as_double()})); });
  add("formation/charge", [this](const Json& p) { return told(room_.formation().charge(app_of(p))); });
  add("formation/take_number", [this](const Json& p) { return told(room_.formation().take_number(app_of(p))); });
  add("formation/come_back", [this](const Json& p) { return told(room_.formation().come_back(app_of(p))); });
}

}  // namespace snake_formation
