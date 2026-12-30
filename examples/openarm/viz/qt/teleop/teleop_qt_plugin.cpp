#include "viz/qt/teleop/teleop_qt_plugin.hpp"

#include <QTimer>

#include "srf_viz/qt/viz_model.hpp"
#include "viz/qt/teleop/teleop_view.hpp"

namespace openarm::qt {

void IphoneImuArmTeleopQtPlugin::initialize(srf_viz::qt::VizHost& host) {
  auto& viz = host.model();
  model_ = std::make_unique<PhoneTeleopModel>(viz.node().context(), phones_, node_);
  view_ = new TeleopView(viz, *model_, mover_, arms_);
  host.add_tab(view_, "teleop.title");
  timer_ = new QTimer(view_);
  QObject::connect(timer_, &QTimer::timeout, view_, [this, &viz] {
    const auto app = viz.focus_robot();
    model_->follow(app, app.empty() ? srf_engine::net::AppFilter() : srf_engine::net::app_named(app));
    model_->tick();
  });
  timer_->start(100);
}

void IphoneImuArmTeleopQtPlugin::shutdown() {
  if (!model_) return;
  timer_->stop();
  delete view_;  // model_ 을 쓴다
  view_ = nullptr;
  model_.reset();
}

}  // namespace openarm::qt
