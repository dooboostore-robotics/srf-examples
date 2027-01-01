#include "nodes/group/group_node.hpp"

#include <algorithm>
#include <cstdio>
#include <utility>

#include "srf_engine/util/i18n/text.hpp"

namespace multi_control {

GroupNode::GroupNode(srf_engine::Context& context)
    : Node(context, "group"), publisher_(create_publisher<srf_engine::msgs::String>("group", srf_engine::QOS_LATCHED)) {
  publisher_.publish(srf_engine::msgs::String{"{}"});  // 늦게 붙은 구독자도 "아직 없음" 을 받는다
}

std::string GroupNode::save(int id, std::vector<std::string> robots) {
  if (id < kFirst || id > kLast) return srf_engine::i18n::english("multi-control-ws.group.the_group_number_is_1");
  std::sort(robots.begin(), robots.end());
  robots.erase(std::unique(robots.begin(), robots.end()), robots.end());
  robots.erase(std::remove(robots.begin(), robots.end(), std::string()), robots.end());
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (robots.empty()) groups_.erase(id);
    else groups_[id] = std::move(robots);
    text = json_locked().dump();
  }
  publisher_.publish(srf_engine::msgs::String{text});
  std::printf("[group] %d: %s\n", id, text.c_str());
  return {};
}

srf_engine::Json GroupNode::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return json_locked();
}

srf_engine::Json GroupNode::json_locked() const {
  srf_engine::Json out = srf_engine::Json::object();
  for (const auto& [id, robots] : groups_) {
    srf_engine::Json names = srf_engine::Json::array();
    for (const auto& name : robots) names.push(name);
    out[std::to_string(id)] = std::move(names);
  }
  return out;
}

}  // namespace multi_control
