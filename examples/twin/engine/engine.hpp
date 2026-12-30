#pragma once
// 이 ws 의 로봇 (터틀봇 + 몸 앞 RealSense) 의 노드들. 실기 (real/) 와 시뮬 (simulator/) 이 같은 엔진이고 장치만 바꿔 끼운다. twin-meter 는 어느 쪽에 붙었는지 모른다
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"

namespace opencr_srf {
class OpenCrBaseHardware;
}
namespace lds03_srf {
class LdsBaseHardware;
}
namespace realsense_srf {
class RealSenseBaseHardware;
}

namespace twin_test {

struct EngineOptions {
  std::string robot_description;    // URDF 본문
  double wheel_radius = 0.033;      // m
  double wheel_separation = 0.287;  // m
  std::string maps_directory;       // 저장한 지도 (twin-meter 가 만든 지도도 여기로 복사해 온다)
};

class Engine {
 public:
  // camera 는 없으면 nullptr (그러면 twin-meter 가 세상을 못 만든다: 점 구름이 없다)
  Engine(srf_engine::Context& context, opencr_srf::OpenCrBaseHardware& opencr, lds03_srf::LdsBaseHardware& lidar, realsense_srf::RealSenseBaseHardware* camera, const EngineOptions& options);
  ~Engine();
  void start();  // 센서 · 제어 루프를 돌린다. 못 하면 std::runtime_error
  void stop();

 private:
  void add_navigation(bool depth);
  srf_engine::Context& context_;
  std::vector<std::unique_ptr<srf_engine::Node>> nodes_;
  bool started_ = false;
};

}  // namespace twin_test
