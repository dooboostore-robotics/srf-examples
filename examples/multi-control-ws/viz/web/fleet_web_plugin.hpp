#pragma once
// 미션 패널 (front/Fleet.ts): 이 App 의 관제 (DispatcherNode) 의 계획 · 시작 · 정지 · 진행
#include "core/fleet_client.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

namespace multi_control {

class FleetWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit FleetWebPlugin(srf_engine::Context& context);
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  FleetClient fleet_;
};

}  // namespace multi_control
