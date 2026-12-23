#pragma once
// 로봇 하나의 노드들. 리더와 팔로워가 같은 엔진이다 — 리더 링크 (leader) 를 주면 팔로워가 된다. 실기와 시뮬도 같다 (장치만 바꿔 끼운다).
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_control/control_manager.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"

namespace opencr_srf {
class OpenCrDevice;
}
namespace lds03_srf {
class LdsDevice;
}
namespace realsense_srf {
class RealSenseCamera;
}

namespace physical_ai {

struct EngineOptions {
  std::string robot_description;    // URDF 본문
  std::string gripper_mask;         // 손목 카메라에 비친 그리퍼 자리 (PHYSICAL_AI_GRIPPER_MASKS 의 파일). 비면 점구름에서 안 거른다
  double wheel_radius = 0.033;      // m
  double wheel_separation = 0.287;  // m (실측, recycling-ws 와 같다)
  std::map<std::string, srf_engine::ParamValue> leader_follower;  // leader_follower 노드의 파라미터 (leader_follower.yaml 의 parameters)
  std::optional<srf_engine::msgs::Pose2D> start;                  // 바닥의 공통 자리 (map) 에서 본 출발 자리 → 고정 TF map → odom. 두 로봇을 한 화면에 놓을 때
};

// 녹화 (--record) 에 담는 팔로워 App 의 토픽
std::vector<std::string> recorded_topics();

class Engine {
 public:
  // lidar · camera (손목 D435) · desk_camera (책상 옆에 세운 것) · leader 는 없으면 nullptr. leader = 리더 App 만 보는 Context (leader_link.hpp) — Engine 보다 오래 산다
  Engine(srf_engine::Context& context, opencr_srf::OpenCrDevice& opencr, lds03_srf::LdsDevice* lidar, realsense_srf::RealSenseCamera* camera, realsense_srf::RealSenseCamera* desk_camera,
         srf_engine::Context* leader, const EngineOptions& options);
  ~Engine();

  bool start();  // 센서 · 제어 루프를 돌린다
  void stop();

 private:
  srf_engine::Context& context_;
  srf_control::ControlManager controls_;  // 노드보다 먼저 만든다 (노드가 소멸할 때 떼어 낸다)
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace physical_ai
