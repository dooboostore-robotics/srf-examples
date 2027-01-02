#pragma once
// Every node of the app. real/ and simulator/ run this same engine: only the two boards, the lidar and the camera differ
#include <memory>
#include <string>
#include <vector>

#include "engine/hardware/legs.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

namespace lds03_srf {
class LdsBaseHardware;
}

namespace realsense_srf {
class RealSenseBaseHardware;
}

namespace chameleon {

struct EngineOptions {
  std::string robot_description;  // URDF text
  bool stand_at_start = false;    // false: a person says "stand" first
  std::string maps_directory;
  std::string policy_folder;  // what ml/rl_walk has learned (policy.yaml, policy.onnx). Empty: only the gait
};

class Engine {
 public:
  // camera: nullptr = none, it finds its way with the lidar alone
  Engine(srf_engine::Context& context, LegBoard& left, LegBoard& right, lds03_srf::LdsBaseHardware& lidar, realsense_srf::RealSenseBaseHardware* camera, const EngineOptions& options);
  ~Engine();
  void start();  // runs the sensor and control loops. Throws std::runtime_error when it cannot
  void stop();
  [[nodiscard]] static std::vector<srf_engine::Remapping> remappings();  // for the options of the context: the nodes of the two arms use the same names, here they become FL/… and FR/…

 private:
  void add_navigation(bool camera);
  void add_arm(const std::string& leg);
  srf_engine::Context& context_;
  const srf_engine::UrdfRobot urdf_;
  Legs legs_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace chameleon
