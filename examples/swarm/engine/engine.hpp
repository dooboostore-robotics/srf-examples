#pragma once
// 드론 한 대의 엔진: 밖에서 장치를 넣어 주면 노드를 조립한다. 실물 (real/main.cpp) 이든 시뮬레이터든 같은 노드가 돈다.
//   없는 장치는 nullptr: 관제 화면에 '모름' 으로 나온다
#include <array>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

#include "srf_drone_swarm/nodes/swarm_member_node.hpp"
#include "srf_tf/nodes/robot_state_publisher_node.hpp"

namespace swarm {
using srf_drone_swarm::FlightBaseHardware;
using srf_drone_swarm::LightBaseHardware;
using srf_drone_swarm::BatteryBaseHardware;
using srf_drone_swarm::SwarmMemberNode;

inline std::string read_urdf(const std::string& path) {
  std::ifstream file(path);
  std::string text{std::istreambuf_iterator<char>(file), {}};
  if (text.empty()) throw std::runtime_error("cannot read " + path);
  return text;
}

class Engine {
 public:
  Engine(srf_engine::Context& context, FlightBaseHardware& flight, LightBaseHardware* light, BatteryBaseHardware* battery, double top_speed, const std::string& urdf)
      : devices_{&flight, light, battery}, member_((start(), context), flight, light, battery, top_speed), description_(context, "robot_state_publisher", {{"robot_description", urdf}}) {}
  ~Engine() {
    for (auto* device : devices_) if (device != nullptr) device->stop();
  }
  [[nodiscard]] const SwarmMemberNode& member() const { return member_; }

 private:
  void start() {
    for (auto* device : devices_) if (device != nullptr) device->start();
  }
  std::array<srf_engine::hardware::Hardware*, 3> devices_;
  SwarmMemberNode member_;
  srf_tf::RobotStatePublisherNode description_;  // 모양 (URDF): viz 가 그린다
};

}  // namespace swarm
