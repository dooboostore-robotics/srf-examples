#pragma once
// The tab "Legs" (front/legs): legs/stand and legs/sit → the services `stand` and `sit` of the walk controller, legs/pose {name} → the service `pose` of the poses node, legs/pick, legs/stow and legs/pick_stop → those of the pick node, which says how far it is on pick_status. How it is held: the topics body_pose and body_pose_state
#include <map>
#include <string>

#include "engine/walk/body_limits.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace chameleon {

class LegsWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit LegsWebPlugin(srf_engine::Context& context, const BodyLimits& limits = {}) : VizWebPlugin({"legs", "Legs", "/chameleon.js", js_options(limits)}), context_(context) {}

  void configure(srf_viz::web::VizWebHost& host) override {
    host.add_topic({"body_pose_state", srf_engine::net::Kind::Pose, srf_engine::QOS_DEFAULT});
    host.add_topic({"pick_status", srf_engine::net::Kind::String, srf_engine::QOS_LATCHED});
    for (const std::string name : {"stand", "sit", "pick", "stow", "pick_stop"}) {
      host.rpc().add_service("legs/" + name, [this, name](const srf_engine::Json&) {
        return answer(context_.services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>(name, {}));
      });
    }
    host.rpc().add_service("legs/pose", [this](const srf_engine::Json& params) {
      return answer(context_.services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("pose", {params["name"].as_string()}));
    });
  }

 private:
  static std::map<std::string, std::string> js_options(const BodyLimits& l) {  // m, rad
    return {{"min_height", std::to_string(l.min_height)}, {"max_height", std::to_string(l.max_height)}, {"min_pitch", std::to_string(l.min_pitch)}, {"max_pitch", std::to_string(l.max_pitch)},
            {"min_roll", std::to_string(l.min_roll)}, {"max_roll", std::to_string(l.max_roll)}, {"min_yaw", std::to_string(l.min_yaw)}, {"max_yaw", std::to_string(l.max_yaw)}};
  }
  static srf_engine::Json answer(const srf_engine::msgs::TriggerResponse& said) {
    auto out = srf_engine::Json::object();
    out["success"] = said.success, out["message"] = said.message;
    return out;
  }
  srf_engine::Context& context_;
};

}  // namespace chameleon
