#pragma once

#include <mutex>
#include <string>

#include "srf_engine/node.hpp"

namespace srf_default_ws {

// 최신 카메라 프레임을 SmolVLM2 sidecar(HTTP)에 보내 질문에 답하는 노드.
// service: vlm/query (String JSON {"question":"..."}) -> answer string
class VlmNode final : public srf_engine::Node {
 public:
  VlmNode(srf_engine::Context& context, std::string url, std::string camera_topic,
          double timeout_s);
  ~VlmNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다

  VlmNode(const VlmNode&) = delete;
  VlmNode& operator=(const VlmNode&) = delete;

 private:
  srf_engine::msgs::String handle_query(const srf_engine::msgs::String& request);

  std::string url_;
  std::string camera_topic_;
  double timeout_s_ = 60.0;

  std::mutex image_mutex_;
  srf_engine::msgs::Image image_;
  bool image_seen_ = false;

  std::mutex context_mutex_;
  std::string robot_context_;

  srf_engine::Subscription<srf_engine::msgs::String> context_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Image> camera_subscription_;
};

}  // namespace srf_default_ws
