#pragma once
// 중앙통제실: 모든 로봇이 붙는 viz App 의 노드. 로봇이 알리는 것 (tf · 장애물 · E-STOP) 을 Formation 에 넣고, Formation 이 정한 목표를 로봇의 bt_navigator 에게 보낸다
//   로봇 = tf 를 내는 App. 붙으면 모두 같은 지도 (artifacts/viz/maps/<지도>, 마커까지) 를 넣어 불러오게 한다: 지도 id 가 같다
//   로봇에는 편대 코드가 없다: 순서 · 뒤따르기 · 충전소는 모두 여기. relay 는 끈다: 한 로봇의 cmd_vel 이 다른 로봇을 몰지 않게
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "formation/formation.hpp"
#include "formation/navigation_driver.hpp"
#include "formation/robot_list.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace snake_formation {

class ControlRoomNode final : public srf_engine::Node {
 public:
  ControlRoomNode(srf_engine::Context& context, const std::string& map_folder, const std::string& config_folder);  // config_folder: 통제실이 적어 두는 것. 지도 · 마커 · 그것을 못 읽으면 예외
  ~ControlRoomNode() override;

  [[nodiscard]] Formation& formation() { return formation_; }
  [[nodiscard]] srf_engine::Json map() const;  // 바탕 지도와 구역 (바뀌지 않는다)
  [[nodiscard]] srf_engine::Json status() const;
  std::string set_initial_pose(std::uint64_t app, const srf_engine::msgs::Pose2D& pose);  // 빈 글 = 됐다, 아니면 까닭

 private:
  void step();
  void hear_battery(std::uint64_t app, const srf_engine::msgs::DiagnosticArray& message);
  void talk();  // 자기 스레드: 답을 기다리는 일 (지도 보내기, 장애물 자국 지우기)
  void give_map(std::uint64_t app);
  void clear_costmap(std::uint64_t app);
  [[nodiscard]] double wall() const;

  const std::string map_folder_, map_name_;
  const srf_engine::msgs::OccupancyGrid grid_;
  const srf_engine::msgs::MapMarkers markers_;
  srf_engine::Parameter<double> leader_speed_, waiting_speed_;
  RobotList robots_;
  NavigationDriver::Client navigate_;
  NavigationDriver::BackUpClient back_up_;
  NavigationDriver::SpinClient spin_;
  Formation formation_;

  mutable std::mutex mutex_;  // 아래 모두
  std::set<std::uint64_t> has_map_;
  std::map<std::uint64_t, std::string> map_error_;
  std::map<std::uint64_t, double> battery_;  // %. 보드가 잘 알리고 있는 로봇만
  std::map<std::uint64_t, std::vector<double>> clear_at_;  // 처음 자리를 찍은 로봇의 장애물 자국을 지울 때들

  std::atomic<bool> closing_{false};
  std::thread talk_;
};

}  // namespace snake_formation
