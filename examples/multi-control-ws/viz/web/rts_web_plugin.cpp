#include "rts_web_plugin.hpp"

#include <exception>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nodes/rts/rts_node.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/service/service_not_found_error.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace multi_control {

using srf_engine::Json;

namespace {
// failed: 멈추라는 말이 안 닿은 로봇
Json stopped(const std::string& failed) {
  Json out = Json::object();
  out["ok"] = failed.empty();
  out["error"] = failed;
  return out;
}
}  // namespace

RtsWebPlugin::RtsWebPlugin(RtsNode* rts, srf_engine::Context& context)
    : VizWebPlugin({"rts", "RTS", "/multi_control_ws.js"}), rts_(rts), fleet_(context, srf_engine::net::app_id(context.id())) {}

void RtsWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  auto& rpc = host.rpc();
  // robots = [{app, x, y, yaw}] (지금 자리, 경유지면 줄의 끝), gather = {x, y, yaw?}
  rpc.add_service("rts/go", [rts = rts_](const Json& p) {
    const auto& at = p["gather"];
    std::vector<gather::Mover> movers;
    for (const auto& robot : p["robots"].as_array())
      movers.push_back({robot["app"].as_string(), robot["x"].as_double(), robot["y"].as_double(), robot["yaw"].as_double(0.0)});
    std::optional<double> yaw;
    if (at.contains("yaw") && !at["yaw"].is_null()) yaw = at["yaw"].as_double();
    std::map<std::string, RtsNode::Pose> placed;
    Json out = Json::object(), refused = Json::object();
    for (const auto& [tag, why] : rts->gather(movers, at["x"].as_double(), at["y"].as_double(), yaw, p["append"].as_bool(false), placed)) refused[tag] = why;
    out["refused"] = std::move(refused);
    out["placed"] = static_cast<double>(placed.size());
    out["map"] = rts->has_map(movers);
    return out;
  });
  rpc.add_stop_service("rts/stop", [rts = rts_](const Json& p) {
    std::vector<std::string> robots;
    for (const auto& app : p["apps"].as_array()) robots.push_back(app.as_string());
    return stopped(rts->stop(robots));
  });
  rpc.add_stop_service("rts/stop_all", [rts = rts_, fleet = fleet_](const Json&) {
    std::string failed = rts->stop_all();
    try {
      if (const auto reply = fleet.stop(); !reply.success) failed += (failed.empty() ? "" : ", ") + reply.message;
    } catch (const srf_engine::ServiceNotFoundError&) {  // 미션이 없는 viz
    } catch (const std::exception& error) {
      failed += (failed.empty() ? "" : ", ") + std::string(error.what());
    }
    return stopped(failed);
  });
  rpc.add_query_service("rts/status", [rts = rts_](const Json&) { return rts->status(); });
}

}  // namespace multi_control
