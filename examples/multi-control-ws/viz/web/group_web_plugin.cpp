#include "group_web_plugin.hpp"

#include <string>
#include <utility>
#include <vector>

#include "nodes/group/group_node.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace multi_control {

using srf_engine::Json;

GroupWebPlugin::GroupWebPlugin(GroupNode* group) : VizWebPlugin({"group", srf_engine::i18n::english("multi-control-ws.group.group_panel"), "/multi_control_ws.js"}), group_(group) {}

void GroupWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  auto& rpc = host.rpc();
  rpc.add_query_service("group/status", [group = group_](const Json&) { return group->status(); });
  rpc.add_query_service("group/save", [group = group_](const Json& p) {
    std::vector<std::string> robots;
    for (const auto& name : p["robots"].as_array()) robots.push_back(name.as_string());
    const std::string why = group->save(static_cast<int>(p["id"].as_int(0)), std::move(robots));
    Json out = Json::object();
    out["ok"] = why.empty();
    out["error"] = why;
    return out;
  });
}

}  // namespace multi_control
