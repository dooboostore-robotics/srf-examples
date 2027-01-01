#include "core/fleet_client.hpp"

#include <exception>
#include <utility>

#include "srf_engine/context.hpp"
#include "srf_engine/util/i18n/error.hpp"

namespace multi_control {

namespace msgs = srf_engine::msgs;
using srf_engine::Json;

namespace {
msgs::String mission(const std::string& policy, double handoff) {
  Json params = Json::object();
  params["policy"] = policy;
  params["handoff"] = handoff;
  return {params.dump()};
}
Json read(const msgs::String& reply) { return Json::parse(reply.data).value_or(Json::object()); }
}  // namespace

FleetClient::FleetClient(srf_engine::Context& context, srf_engine::net::AppFilter owner) : context_(context), owner_(std::move(owner)) {}

template <class Response, class Request>
Response FleetClient::call(const std::string& method, const Request& request) const {
  try {
    return context_.services().call<Request, Response>("dispatcher/" + method, request, owner_);
  } catch (const srf_engine::ServiceNotFoundError&) {
    throw srf_engine::i18n::ErrorOf<srf_engine::ServiceNotFoundError>("multi-control-ws.fleet.no_dispatcher");
  }
}

Json FleetClient::status() const { return read(call<msgs::String>("status", msgs::TriggerRequest{})); }
Json FleetClient::plan(const std::string& policy, double handoff) const { return read(call<msgs::String>("plan", mission(policy, handoff))); }
msgs::TriggerResponse FleetClient::run(const std::string& policy, double handoff) const { return call<msgs::TriggerResponse>("run", mission(policy, handoff)); }
msgs::TriggerResponse FleetClient::go_home() const { return call<msgs::TriggerResponse>("go_home", msgs::TriggerRequest{}); }
msgs::TriggerResponse FleetClient::clear(const std::string& robot) const { return call<msgs::TriggerResponse>("clear", msgs::String{robot}); }
msgs::TriggerResponse FleetClient::stop() const {
  const auto owners = context_.services().owners("dispatcher/stop", owner_);
  if (owners.size() < 2) return call<msgs::TriggerResponse>("stop", msgs::TriggerRequest{});
  msgs::TriggerResponse all{true, ""};
  for (const auto id : owners) {
    msgs::TriggerResponse one;
    try {
      one = FleetClient(context_, srf_engine::net::app_id(id)).stop();
    } catch (const std::exception& error) {
      one = {false, error.what()};
    }
    if (!one.success) all.message += (all.success ? "" : ", ") + one.message, all.success = false;
  }
  return all;
}

}  // namespace multi_control
