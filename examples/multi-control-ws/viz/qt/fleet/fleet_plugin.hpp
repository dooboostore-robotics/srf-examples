#pragma once
// 관제 · 미션 패널 (웹 front/Fleet.ts 와 같은 것). 관제는 viz-web 안에 있다: Qt 도 그 App 에 붙어 있어야 한다 (--server <그 PC>:9100)
#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;

namespace multi_control {

class FleetPlugin final : public srf_viz::qt::VizPlugin {
 public:
  FleetPlugin();
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  QDockWidget* dock_ = nullptr;
};

}  // namespace multi_control
