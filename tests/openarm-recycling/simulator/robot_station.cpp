#include "robot_station.hpp"

#include <utility>

namespace openarm_recycling {

RobotStation::RobotStation(srf_simulator::Simulator& simulator, srf_simulator::robots::ArmRobot& body, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check, srf_engine::Context::Options options)
    : body_(body), app_(nullptr, std::move(options)), device_(arms.joints()) {
  body_.set_manual_arm(false);  // 처음부터 제어기의 명령을 듣는다
  simulator.add_plugin(device_, simulator.add_robot(body_, app_));
  robot_ = std::make_unique<openarm::Robot>(app_.context(), device_, arms, check, openarm::Robot::Start::Active);
  robot_->start();
}

}  // namespace openarm_recycling
