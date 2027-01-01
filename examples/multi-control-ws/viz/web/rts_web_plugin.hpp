#pragma once
// RTS 조작 (front/RtsPlugin.ts): 2D 지도에서 로봇 고르기 · 오른쪽 클릭 이동 · 경유지 · 정지. 목표는 RtsNode 가 로봇마다 보낸다
//   rts/stop_all (Esc): RTS 목표 모두 + 이 App 의 미션 정지 (Fleet 패널의 정지와 같다)
#include "core/fleet_client.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

namespace multi_control {
class RtsNode;

class RtsWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  RtsWebPlugin(RtsNode* rts, srf_engine::Context& context);
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  RtsNode* rts_;
  FleetClient fleet_;
};

}  // namespace multi_control
