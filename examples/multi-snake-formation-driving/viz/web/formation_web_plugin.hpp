#pragma once
// 편대 화면 (front/): 가운데 탭 = 지도, 오른쪽 탭 = 미션 단추와 로봇 줄. 부르는 것은 모두 이 App 의 중앙통제실 노드
#include "nodes/control_room_node.hpp"
#include "srf_viz/web/viz_web_plugins.hpp"

namespace snake_formation {

class FormationWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit FormationWebPlugin(ControlRoomNode& room);
  void configure(srf_viz::web::VizWebHost& host) override;

 private:
  ControlRoomNode& room_;
};

}  // namespace snake_formation
