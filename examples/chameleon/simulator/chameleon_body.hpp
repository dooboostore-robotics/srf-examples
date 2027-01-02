#pragma once
// The body in the simulator. The simulator makes one hand out of two fingers (legs.gripper in configs/simulator/robots); here all four legs have the same hand, so each of them can be a foot or take a thing.
// The fingers are motors like the others (legs.joints); what is missing for a hand is flat pads, stops that do not give way, and the linkage that moves both fingers at once
#include "srf_simulator/robots/arm_robot.hpp"

namespace chameleon {

class ChameleonBody final : public srf_simulator::robots::ArmRobot {
 public:
  using ArmRobot::ArmRobot;

 protected:
  void prepare_body(mjSpec* robot) override;
};

}  // namespace chameleon
