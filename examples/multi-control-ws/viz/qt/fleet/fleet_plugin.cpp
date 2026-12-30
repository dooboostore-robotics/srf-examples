#include "qt/fleet/fleet_plugin.hpp"

#include <QDockWidget>
#include <QMainWindow>

#include "qt/fleet/fleet_panel.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/viz_model.hpp"

namespace multi_control {

FleetPlugin::FleetPlugin() : VizPlugin({"fleet", srf_viz::i18n::english("multi-control-ws.main.fleet"), "1.0", {}}) {}

void FleetPlugin::initialize(srf_viz::qt::VizHost& host) {
  if (dock_ != nullptr) return;
  dock_ = new QDockWidget("multi-control-ws.fleet.fleet_mission", &host.window());
  dock_->setObjectName("fleetDock");
  dock_->setProperty("srfTab", "multi-control-ws.main.fleet");
  dock_->setProperty("srfRoute", "none");  // 고른 App 이 아니라 관제에게 부탁한다 (웹 allApps)
  dock_->setWidget(new FleetPanel(FleetClient(host.model().node().context()), dock_));
  host.add_dock(dock_, Qt::RightDockWidgetArea);
}

void FleetPlugin::shutdown() {
  if (dock_ == nullptr) return;
  dock_->deleteLater();
  dock_ = nullptr;
}

}  // namespace multi_control
