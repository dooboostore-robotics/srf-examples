#include "simulator/chameleon_body.hpp"

#include <mujoco/mujoco.h>

#include <stdexcept>
#include <string>

#include "engine/walk/leg.hpp"
#include "srf_simulator/physics.hpp"

namespace chameleon {

// Pads, stops and the linkage of the two fingers. Pads and stops with the values of the hand of srf-simulator (src/robots/arm.cpp, which says why): MuJoCo fills the hollow of a finger mesh, and a can slides out of the wedge that gives
void ChameleonBody::prepare_body(mjSpec* robot) {
  ArmRobot::prepare_body(robot);
  constexpr double kStiff = 0.005;                        // s, how fast a contact pushes back
  constexpr double kPad[3] = {0.030, 0.008, 0.024}, kPadX = 0.050;  // m, and how far out on the finger
  for (const std::string leg : kLegs) {
    for (const bool left : {true, false}) {
      const std::string finger = leg + (left ? "_gripper_left" : "_gripper_right");
      auto* body = mjs_findBody(robot, (finger + "_link").c_str());
      auto* joint = mjs_asJoint(mjs_findElement(robot, mjOBJ_JOINT, (finger + "_joint").c_str()));
      if (body == nullptr || joint == nullptr) throw std::runtime_error("the body has no finger " + finger);
      if (auto* mesh = mjs_asGeom(mjs_firstChild(body, mjOBJ_GEOM, false)); mesh != nullptr) mesh->contype = mesh->conaffinity = 0;
      auto* pad = mjs_addGeom(body, nullptr);
      pad->type = mjGEOM_BOX;
      for (int i = 0; i < 3; ++i) pad->size[i] = kPad[i] / 2.0;
      pad->pos[0] = kPadX, pad->pos[1] = (left ? 1.0 : -1.0) * pad->size[1], pad->pos[2] = 0.0;
      pad->contype = srf_simulator::kRobotContype, pad->conaffinity = srf_simulator::kRobotConaffinity, pad->group = srf_simulator::kRobotGroup;
      pad->condim = 4, pad->friction[0] = 1.0, pad->friction[1] = 0.01, pad->solref[0] = kStiff;  // 4: the thing does not turn between the pads either
      pad->mass = pad->density = 0.0;
      joint->limited = mjLIMITED_TRUE, joint->solref_limit[0] = kStiff, joint->solimp_limit[0] = 0.99, joint->solimp_limit[1] = 0.999;
    }
    auto* linkage = mjs_addEquality(robot, nullptr);  // one motor moves both fingers: without this the one that pushes a little less gives way, and the thing wanders to its side
    linkage->type = mjEQ_JOINT, linkage->objtype = mjOBJ_JOINT, linkage->active = 1;
    mjs_setString(linkage->name1, (leg + "_gripper_right_joint").c_str()), mjs_setString(linkage->name2, (leg + "_gripper_left_joint").c_str());
    for (int i = 0; i < 5; ++i) linkage->data[i] = i == 1 ? 1.0 : 0.0;  // right = left
    linkage->solref[0] = kStiff;
  }
}

}  // namespace chameleon
