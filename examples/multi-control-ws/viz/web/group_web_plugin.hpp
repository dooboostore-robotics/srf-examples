#pragma once
// 무리 (부대) 패널 (front/GroupPlugin.ts): 번호 1..9 마다 로봇 이름. GroupNode 가 가지고 토픽 "group" 으로 알린다.
//   고르기 · 정지는 RTS (front/RtsPlugin.ts) 가 한다. RTS 의 Shift+숫자 · 숫자도 같은 무리를 쓴다
#include "srf_viz/web/viz_web_plugins.hpp"

namespace multi_control {
class GroupNode;

class GroupWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit GroupWebPlugin(GroupNode* group);
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  GroupNode* group_;
};

}  // namespace multi_control
