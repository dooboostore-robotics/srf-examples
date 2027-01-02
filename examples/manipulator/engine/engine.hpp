#pragma once
// 앱의 노드 전부. real/ 과 simulator/ 가 같은 것을 돌리고 장치만 다르다
//   카메라 → esdf (3D 지도) → moveit_planner → moveit_executor → joint_trajectory_controller ┐
//   rl_reach_controller/target_pose → rl_reach_controller (배운 정책)                        ├ joint_state_mux (10 · 40 · 100: 높은 것이 이긴다) → arm_joint_command → arm_command_controller
//   화면의 관절 슬라이더 (arm_joint_command_teleop)                                          ┘
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace opencr_srf {
class OpenCrBaseHardware;
}
namespace realsense_srf {
class RealSenseBaseHardware;
}

namespace manipulator {

struct EngineOptions {
  std::string robot_description, robot_description_semantic;  // URDF · SRDF 본문
  srf_engine::Json manipulation;                              // configs/manipulation_*.yaml
  std::string configs_directory;                              // manipulation 의 상대 경로가 여기 기준
  std::string gripper_mask;                                   // 컬러 영상 속 제 그리퍼 (파일)
};

class Engine {
 public:
  // camera 가 없으면 3D 지도도 없다: 계획기가 물체를 모르고 간다 (read_esdf_world 가 꺼진다)
  Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, realsense_srf::RealSenseBaseHardware* camera, const EngineOptions& options);
  ~Engine();
  void start();  // 센서와 제어 루프를 돌린다. 못 하면 std::runtime_error
  void stop();

 private:
  srf_engine::Context& context_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace manipulator
