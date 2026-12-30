#include "fleet_web_plugin.hpp"

#include <exception>

#include "srf_engine/context.hpp"
#include "srf_engine/service/service_not_found_error.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace multi_control {

using srf_engine::Json;

namespace {
Json failed(const std::string& why) {
  Json out = Json::object();
  out["error"] = why;
  return out;
}

Json told(const srf_engine::msgs::TriggerResponse& reply) {
  Json out = failed(reply.message);
  out["ok"] = reply.success;
  return out;
}

// ask 의 답. 못 부르면 까닭
template <class Ask>
srf_viz::web::WebRpc::Handler answer(Ask ask) {
  return [ask](const Json& params, const srf_viz::web::WebRpc::Notify&) {
    try {
      return ask(params);
    } catch (const srf_engine::ServiceNotFoundError&) {
      return failed(srf_engine::i18n::english("multi-control-ws.main.no_mission_artifacts_viz_fleet"));
    } catch (const std::exception& error) {
      return failed(error.what());
    }
  };
}
}  // namespace

FleetWebPlugin::FleetWebPlugin(srf_engine::Context& context)
    : VizWebPlugin({"fleet", srf_engine::i18n::english("multi-control-ws.main.fleet"), "/multi_control_ws.js"}), fleet_(context, srf_engine::net::app_id(context.id())) {}

void FleetWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  auto& rpc = host.rpc();
  rpc.add("fleet/status", answer([fleet = fleet_](const Json&) { return fleet.status(); }));
  rpc.add("fleet/plan", answer([fleet = fleet_](const Json& p) { return fleet.plan(p["policy"].as_string("reassign"), p["handoff"].as_double(3.0)); }));
  rpc.add("fleet/run", answer([fleet = fleet_](const Json& p) { return told(fleet.run(p["policy"].as_string("reassign"), p["handoff"].as_double(3.0))); }));
  rpc.add("fleet/home", answer([fleet = fleet_](const Json&) { return told(fleet.go_home()); }));
  rpc.add("fleet/stop", answer([fleet = fleet_](const Json&) { return told(fleet.stop()); }));
}

}  // namespace multi_control
